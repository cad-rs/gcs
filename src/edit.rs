//! Editing vocabulary shared by the sketch containers: the state of a
//! constraint slot and the errors a model check can report.
//!
//! Entities and constraints are addressed by their position in the lists
//! they were added to. Those positions are stable: removing something
//! leaves its slot in place (marked removed) instead of shifting everything
//! after it, so an index a host holds keeps meaning the same thing.

use crate::entity::EntityKind;

/// Whether a constraint takes part in solving.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum ConstraintState {
    /// Enforced by the solver.
    #[default]
    Active,
    /// Kept but not enforced: a reference ("driven") dimension that is only
    /// measured, or a constraint switched off for the moment. It can be
    /// made active again.
    Suppressed,
    /// Deleted. The slot stays so the indices of other constraints do not
    /// shift; it cannot be brought back.
    Removed,
}

/// What a `compact` did ([`crate::Sketch::compact`]): for each old entity id
/// and constraint index, the new one, or `None` for what was removed and is
/// gone.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct Renumbering {
    /// Per old entity id: the new one.
    pub entities: Vec<Option<usize>>,
    /// Per old constraint index: the new one.
    pub constraints: Vec<Option<usize>>,
}

impl Renumbering {
    /// The new id of entity `old`; none for one that is gone, or never was.
    pub fn entity(&self, old: usize) -> Option<usize> {
        self.entities.get(old).copied().flatten()
    }

    /// The new index of constraint `old`; none for one that is gone, or never
    /// was.
    pub fn constraint(&self, old: usize) -> Option<usize> {
        self.constraints.get(old).copied().flatten()
    }

    /// Of `old`, one for each old entity (of an assembly, each body: its
    /// positions or its rotations), those of the entities that are left, in
    /// their new order.
    pub fn kept<T: Clone>(&self, old: &[T]) -> Vec<T> {
        let each = self.entities.iter().zip(old);
        each.filter(|(new, _)| new.is_some())
            .map(|(_, v)| v.clone())
            .collect()
    }
}

/// That there are more (`len`) of `what` than there are (`count`) of `of`,
/// which has one each at most.
#[cfg(feature = "serde")]
pub(crate) fn longer(what: &str, len: usize, of: &str, count: usize) -> Option<String> {
    (len > count).then(|| format!("{len} {what} for {count} {of}"))
}

/// A defect found by a model check: [`Sketch::validate`][crate::Sketch::validate]
/// or [`SpaceSketch::validate`][crate::space3d::SpaceSketch::validate].
///
/// `K` is the entity-kind type of the family: [`EntityKind`] for the 2D
/// sketch (the default), `SpaceEntityKind` for the 3D one (see
/// [`SpaceSketchError`][crate::space3d::SpaceSketchError]).
#[derive(Debug, Clone, PartialEq)]
pub enum SketchError<K: 'static = EntityKind> {
    /// A constraint refers to an entity index beyond the entity list.
    EntityOutOfRange {
        /// Index of the constraint.
        constraint: usize,
        /// The entity index it refers to.
        entity: usize,
    },
    /// A constraint refers to an entity that has been removed.
    EntityRemoved {
        /// Index of the constraint.
        constraint: usize,
        /// The removed entity.
        entity: usize,
    },
    /// A constraint refers to an entity of a kind it cannot apply to (a
    /// radius on a line, the start point of a circle).
    WrongEntityKind {
        /// Index of the constraint.
        constraint: usize,
        /// The entity referred to.
        entity: usize,
        /// The kind that entity has.
        found: K,
        /// The kinds the reference accepts; empty where the reference itself
        /// is of the wrong form (a centre, asked which way its curve runs).
        expected: &'static [K],
    },
    /// A constraint that carries a number which is NaN or infinite: a
    /// dimension value, a target position or a direction.
    NonFiniteValue {
        /// Index of the constraint.
        constraint: usize,
    },
    /// A parameter that is NaN or infinite.
    NonFiniteParameter {
        /// Index into the parameter vector.
        index: usize,
    },
    /// A constraint on two points of one curve, given points of two. Only
    /// the 2D family has such a constraint (`CurveLength`).
    DifferentCurves {
        /// Index of the constraint.
        constraint: usize,
        /// The curves the two points are on.
        curves: [usize; 2],
    },
    /// A constraint on entities that do not fit it together, each of them
    /// being of a kind it can be on. Only the 2D family has such
    /// (`Copy`, `Rigid`).
    Misfit {
        /// Index of the constraint.
        constraint: usize,
        /// What is wrong.
        defect: &'static str,
    },
    /// A contact that is on no curve: the entity it names does not exist,
    /// has been removed, or is not one that has points along it. Only the
    /// 2D family has contacts.
    ContactWithoutCurve {
        /// The contact entity.
        contact: usize,
    },
    /// An offset that is of no curve: the entity it names does not exist, has
    /// been removed, or has no points along it, or is an offset itself. Only
    /// the 2D family has them.
    OffsetWithoutCurve {
        /// The offset entity.
        offset: usize,
    },
    /// A spline whose degree, knots and weights do not make a curve of its
    /// control points. Only the 2D family has them.
    SplineDefect {
        /// The spline entity.
        spline: usize,
        /// What is wrong with it.
        defect: &'static str,
    },
    /// A constraint addresses a control point its spline does not have.
    ControlPointOutOfRange {
        /// Index of the constraint.
        constraint: usize,
        /// The spline entity.
        entity: usize,
        /// The control point asked for.
        index: usize,
        /// How many control points the spline has.
        count: usize,
    },
    /// A constraint is to be replaced in a slot that is not there.
    ConstraintOutOfRange {
        /// The slot.
        constraint: usize,
    },
}

impl<K: std::fmt::Debug> std::fmt::Display for SketchError<K> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            SketchError::EntityOutOfRange { constraint, entity } => write!(
                f,
                "constraint {constraint} refers to entity {entity}, which does not exist"
            ),
            SketchError::EntityRemoved { constraint, entity } => write!(
                f,
                "constraint {constraint} refers to entity {entity}, which has been removed"
            ),
            SketchError::WrongEntityKind {
                constraint,
                entity,
                found,
                expected: [],
            } => write!(
                f,
                "constraint {constraint} asks which way a curve runs at a point of entity {entity}, a {found:?}, that is on no curve"
            ),
            SketchError::WrongEntityKind {
                constraint,
                entity,
                found,
                expected,
            } => write!(
                f,
                "constraint {constraint} refers to entity {entity}, a {found:?}, where it needs one of {expected:?}"
            ),
            SketchError::NonFiniteValue { constraint } => {
                write!(f, "constraint {constraint} has a value that is not finite")
            }
            SketchError::NonFiniteParameter { index } => {
                write!(f, "parameter {index} is not finite")
            }
            SketchError::DifferentCurves {
                constraint,
                curves: [a, b],
            } => write!(
                f,
                "constraint {constraint} is between two points of one curve, and is given one of {a} and one of {b}"
            ),
            SketchError::Misfit { constraint, defect } => {
                write!(f, "constraint {constraint} {defect}")
            }
            SketchError::OffsetWithoutCurve { offset } => {
                write!(f, "offset {offset} is of no curve")
            }
            SketchError::ContactWithoutCurve { contact } => write!(
                f,
                "contact {contact} is on no curve (a line, a circle, an ellipse, an arc or a spline)"
            ),
            SketchError::SplineDefect { spline, defect } => {
                write!(f, "spline {spline} {defect}")
            }
            SketchError::ControlPointOutOfRange {
                constraint,
                entity,
                index,
                count,
            } => write!(
                f,
                "constraint {constraint} addresses control point {index} of spline {entity}, which has {count}"
            ),
            SketchError::ConstraintOutOfRange { constraint } => {
                write!(f, "there is no constraint {constraint}")
            }
        }
    }
}

/// `errors` on one line each, for a panic that says what was wrong.
pub(crate) fn listed<E: std::fmt::Display>(errors: &[E]) -> String {
    let lines: Vec<String> = errors.iter().map(E::to_string).collect();
    lines.join(
        "
",
    )
}

impl<K: std::fmt::Debug> std::error::Error for SketchError<K> {}
