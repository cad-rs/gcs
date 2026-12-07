//! What one more constraint would do, without diagnosing the whole system
//! again.
//!
//! A what-if probe (`Sketch::what_if`, `SpaceSketch::what_if`,
//! `rigid3d::assembly_what_if`) knows the connected components of a system and
//! keeps the diagnosis of each that a candidate has touched. Asked about a
//! candidate, it diagnoses the components it touches with it, and compares. So
//! the verdict is the one [`crate::Diagnosis`] gives with the candidate added:
//! [`Verdict::Independent`] when the rank grows by its number of equations;
//! otherwise [`Verdict::Conflicting`] when the diagnosis would name a constraint
//! conflicting that it does not name now, [`Verdict::PartiallyRedundant`]
//! likewise for the gray band, and [`Verdict::Redundant`] when neither.
//!
//! The system itself is not touched. Like the diagnosis, the answer is at the
//! current parameters: probe a solved system. And as the diagnosis does, it
//! takes a disagreement for a conflict only when a solve, on a copy with the
//! candidate added, of the components it joins does not meet them (see
//! [`crate::diagnosis`], "Geometry that has not been solved yet"): a
//! coincidence that a chain of circles can only meet folded onto itself is
//! [`Verdict::Redundant`] there, not conflicting. So an answer of
//! [`Verdict::Conflicting`] costs a failed solve of those components as well,
//! several times the diagnosis alone; the others cost what they did.

use std::cell::OnceCell;

use crate::diagnosis::Diagnosis;
use crate::system::{self, Equations, Gauge, Settle};

/// What adding a constraint would make of it (see the
/// [module docs](self)).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub enum Verdict {
    /// Every equation of it is independent of the system: it takes away as
    /// many freedoms as it has equations.
    Independent,
    /// Some equation of it depends on the system and agrees with it.
    Redundant,
    /// Some equation of it depends on the system and only nearly agrees
    /// (the gray band of [`crate::Diagnosis::partially_redundant`]).
    PartiallyRedundant,
    /// Some equation of it depends on the system and disagrees: the
    /// diagnosis would name a conflict it does not name now.
    Conflicting,
}

/// The answer of a what-if probe about one candidate constraint.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct Addition {
    /// What adding it would come to.
    pub verdict: Verdict,
    /// How many degrees of freedom adding it would take away (the drop of
    /// [`crate::Diagnosis::dof`]), from none up to its number of
    /// equations.
    pub removes: usize,
}

impl Addition {
    /// What a constraint of nothing to add does: nothing.
    pub(crate) const NOTHING: Addition = Addition {
        verdict: Verdict::Independent,
        removes: 0,
    };

    /// What adding `equations` equations makes of a system diagnosed as
    /// `before` without them and `after` with them.
    pub(crate) fn between(before: &Diagnosis, after: &Diagnosis, equations: usize) -> Self {
        let grew = |now: &[usize], then: &[usize]| now.iter().any(|c| !then.contains(c));
        let verdict = if after.rank == before.rank + equations {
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
}

/// A system as it stands, component by component.
pub(crate) struct Probe<E, G> {
    eqs: E,
    params: Vec<f64>,
    fixed: Vec<bool>,
    gauge: G,
    components: Vec<Vec<usize>>,
    /// Per column, the component whose rows list it.
    component_of: Vec<usize>,
    /// The diagnosis of each component alone.
    alone: Vec<OnceCell<Diagnosis>>,
}

impl<E: Equations, G: Gauge> Probe<E, G> {
    pub(crate) fn new(eqs: E, params: Vec<f64>, fixed: Vec<bool>, gauge: G) -> Self {
        let components = system::components(&eqs, &params);
        let component_of = system::column_components(&eqs, &components, &params);
        Self {
            eqs,
            params,
            fixed,
            gauge,
            alone: components.iter().map(|_| OnceCell::new()).collect(),
            components,
            component_of,
        }
    }

    /// The diagnosis of the constraints `group`, read where `settle` leaves
    /// those that conflict where they stand.
    fn diagnose(&self, group: &[usize], settle: Settle<'_>) -> Diagnosis {
        let (params, fixed) = (&self.params, &self.fixed);
        system::diagnose_of_settled(&self.eqs, group, params, fixed, &self.gauge, settle)
    }

    /// What adding constraint `candidate` of `with` — this system's
    /// equations with the candidate appended, over the same columns, with
    /// the held columns `fixed_with` — would do. `settle` and `settle_with`
    /// are the family's solves of what conflicts, without the candidate and
    /// with it.
    pub(crate) fn would_add<W: Equations + ?Sized>(
        &self,
        with: &W,
        fixed_with: &[bool],
        candidate: usize,
        settle: Settle<'_>,
        settle_with: Settle<'_>,
    ) -> Addition {
        let equations = with.equation_count(candidate);
        if equations == 0 {
            return Addition::NOTHING;
        }
        let params = &self.params;
        let listed = system::touched_params(with, &[candidate], params);
        let mut merged: Vec<usize> = listed.iter().map(|&p| self.component_of[p]).collect();
        merged.retain(|&c| c != usize::MAX);
        merged.sort_unstable();
        merged.dedup();
        let components = merged.iter().flat_map(|&c| &self.components[c]);
        let mut group: Vec<usize> = components.copied().collect();
        group.sort_unstable();

        let several;
        let before = if let [one] = merged[..] {
            self.alone[one].get_or_init(|| self.diagnose(&group, settle))
        } else {
            several = self.diagnose(&group, settle);
            &several
        };
        group.push(candidate);
        let gauge = &self.gauge;
        let after =
            system::diagnose_of_settled(with, &group, params, fixed_with, gauge, settle_with);
        Addition::between(before, &after, equations)
    }
}
