//! What is wrong with a sketch or an assembly, and what would mend it: for a
//! host that is to act on a diagnosis rather than show it (an agent, say),
//! each problem with the edits that would put it right
//! ([`crate::Sketch::advise`], [`crate::space3d::SpaceSketch::advise`],
//! [`crate::rigid3d::advise_assembly`]).
//!
//! A conflict is a set of constraints that cannot all hold, and that can
//! without any one of them ([`crate::Sketch::conflicts`]); what mends it is to
//! take one of them out, or, for a dimension, to give it the value the others
//! make it: the sketch solved without that dimension measures it so. A value
//! is given only when it is seen to mend: given it, the dimension is in no
//! conflict. A redundant constraint asks for nothing the others do not; what
//! mends it is to take it out. A sketch that can still move is defined by
//! dimensions that each take one of its freedoms and repeat nothing
//! ([`crate::Sketch::auto_dimensions`]; an assembly has none to offer).
//!
//! The fixes are of the constraints of the family: `C` is
//! [`crate::Constraint`] for a 2D sketch, [`crate::space3d::SpaceConstraint`]
//! for a 3D one and [`crate::rigid3d::Constraint`] for an assembly.

use crate::constraint::Constraint;
use crate::entity::EntityId;

/// A problem of a sketch, and the edits that would mend it, the first the one
/// to try first.
#[derive(Debug, Clone)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct Advice<C = Constraint> {
    /// What is wrong.
    pub problem: Problem,
    /// What would mend it, each by itself.
    pub fixes: Vec<Fix<C>>,
}

/// What is wrong with a sketch or an assembly.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[cfg_attr(feature = "serde", serde(rename_all = "snake_case"))]
pub enum Problem {
    /// These constraints cannot all hold, and without any one of them the
    /// rest can; the newest first.
    Conflict {
        /// The constraints, by index.
        constraints: Vec<usize>,
    },
    /// This constraint holds, but asks for nothing the others do not.
    Redundant {
        /// The constraint, by index.
        constraint: usize,
    },
    /// The sketch (the assembly) can still move.
    UnderDefined {
        /// How many freedoms are left.
        dof: i64,
        /// The entities (the bodies) that can move.
        entities: Vec<EntityId>,
    },
}

/// An edit that would mend a problem.
#[derive(Debug, Clone)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[cfg_attr(feature = "serde", serde(rename_all = "snake_case"))]
pub enum Fix<C = Constraint> {
    /// Give a dimension the value the rest make it.
    SetValue {
        /// The dimension, by index.
        constraint: usize,
        /// The value that mends it.
        value: f64,
        /// The value it has.
        now: f64,
    },
    /// Take a constraint out.
    Remove {
        /// The constraint, by index.
        constraint: usize,
    },
    /// Add a dimension: it takes a freedom away and repeats nothing.
    Add {
        /// The dimension, set to what it measures.
        constraint: C,
    },
}
