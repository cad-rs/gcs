//! # gcs — geometric constraint solver
//!
//! A standalone geometric constraint solver (GCS) with three solver families
//! over one shared Newton-Raphson least-squares core:
//!
//! - **2D sketch** ([`Sketch`]): points, lines, circles, ellipses, arcs,
//!   B-splines and contacts on them — the sketcher workhorse (coincidence,
//!   tangency, dimensions, anchoring, ...).
//! - **3D geometric** ([`space3d::SpaceSketch`]): points, lines, planes,
//!   spheres, cylinders, cones, tori, circles, arcs and Bezier splines in
//!   space, and workplanes that each carry a 2D sketch.
//! - **3D rigid pose** ([`rigid3d`]): per-body 6-DoF position + orientation
//!   (quaternion manifold) — the assembly/mate solving kernel.
//!
//! The core treats a constraint system as `F(x) = 0` over a flat parameter
//! vector. Every constraint supplies its residuals and its analytic Jacobian
//! rows; the step is the Gauss–Newton step (the shortest one for an
//! under-constrained system), taken inside a trust radius. Systems are split into
//! the connected components of the constraint graph and solved one
//! component at a time. See [`numerics`].
//!
//! A solve that does not converge leaves the geometry as it found it (per
//! component) and says why in [`SolveResult::status`]; [`SolveOptions`]
//! selects the tolerance, the iteration limit and that failure policy.
//!
//! [`Sketch::diagnose`] reports the true (rank-based) degrees of freedom and
//! the redundant / conflicting constraints; see [`diagnosis`].
//!
//! The crate depends only on `glam`; serialization of the constraint data
//! model is available behind the optional `serde` feature.
//!
//! # What is not there
//!
//! A model built through its methods stays one to solve: a constraint is
//! checked as it is added or put in another's slot, and one that refers to an
//! entity (or body, or joint) that is not there, was removed or is of another
//! kind, or has a value that is not finite, is refused. `try_add_constraint`
//! and `try_replace_constraint` say why ([`SketchError`],
//! [`rigid3d::AssemblyError`]); `check_constraint` asks without adding. On such
//! a model no solve or query panics.
//!
//! A call that can say no says no to an id, an index or a point that is not
//! there: `false`, `None`, nothing removed, nothing selected
//! ([`Sketch::remove_constraint`], [`Sketch::constraint_value`],
//! [`Sketch::flip`], [`Sketch::solve_near`], [`Sketch::fix_entity`] and the
//! like). What still panics says so under its `# Panics`, and is a mistake
//! of the program that calls it rather than of what it was given:
//!
//! - `add_constraint`, `replace_constraint` and `would_add` of a constraint
//!   that does not fit (their `try_` forms, or `check_constraint` first, are
//!   for what a user gave);
//! - reading what is not there where the answer has no "none": a point's
//!   coordinates ([`Sketch::point_coords`]; [`Sketch::has_point`] asks
//!   first), an entity's parameters, a workplane, a drag or dimensions from a
//!   point that is not one;
//! - the builders of entities made of others, of what cannot be made of
//!   (`add_contact` on what is no curve, `add_copy`, `add_rigid`,
//!   `add_offset`, a spline of too few points);
//! - parameters or poses of another count than the model's
//!   (`set_params`, the assembly calls given positions and rotations).
//!
//! A model read with `serde` directly, or changed through its public fields,
//! has had no check: [`Sketch::validate`] (and the 3D and assembly
//! `validate`) tells what is wrong with it, and `interchange` reads only
//! models that pass it.
//!
//! # Quick start (2D)
//!
//! ```
//! use gcs::Sketch;
//! use gcs::constraint::Constraint;
//!
//! let mut sk = Sketch::new();
//! let p1 = sk.add_point(0.0, 0.0);
//! let p2 = sk.add_point(3.0, 4.0);
//!
//! // Fix p1 at the origin
//! sk.add_constraint(Constraint::fix_point(p1, 0.0, 0.0));
//! // Constrain the distance p1→p2 to exactly 5
//! sk.add_constraint(Constraint::point_distance(p1, p2, 5.0));
//!
//! let result = sk.solve();
//! assert!(result.converged);
//! ```

#![forbid(unsafe_code)]
#![deny(missing_docs)]

pub mod advice;
mod alias;
pub mod alternatives;
mod autodim;
mod branch;
mod cholesky;
mod closed_form;
pub mod conflict;
pub mod constraint;
pub mod copies;
mod curve;
pub mod curves;
pub mod diagnosis;
pub mod drag;
pub mod edit;
mod elimination;
pub mod entity;
pub mod expression;
mod follow;
pub mod freedom;
pub mod graph;
pub mod infer;
#[cfg(feature = "serde")]
pub mod interchange;
mod jump;
mod limits;
pub mod mobility;
pub mod names;
pub mod numerics;
mod offset;
mod portable;
mod refine;
mod restart;
pub mod rigid3d;
pub mod sensitivity;
pub mod sketch;
pub mod solver;
pub mod space3d;
mod sparse_step;
mod spline;
pub mod status;
mod structure;
mod system;
mod variables;
pub mod whatif;

pub use advice::{Advice, Fix, Problem};
pub use alternatives::Alternative;
pub use conflict::Conflict;
pub use constraint::Constraint;
pub use copies::By;
pub use diagnosis::Diagnosis;
pub use drag::{Drag, DragFrame};
pub use edit::{ConstraintState, Renumbering, SketchError};
pub use entity::{Entity, EntityId, EntityKind, PointRef};
pub use expression::Expr;
pub use freedom::{EntityFreedom, Measure, Motion2, Motion3};
pub use infer::{Inference, Tolerances};
pub use names::{NameError, Names};
pub use numerics::{FailurePolicy, SolveOptions, SolveResult, SolveStatus, Stop};
pub use sensitivity::Derivatives;
pub use sketch::{
    Construction, ConstructionStep, DofReport, SensitivityProbe, Sides, Sketch, SplineHandles,
    WhatIf,
};
pub use space3d::SpaceSketch;
pub use spline::{Spline, SplineThrough};
pub use status::{ConstraintStatus, EntityStatus, Status};
pub use whatif::{Addition, Verdict};

/// The curated public surface in one `use`.
pub mod prelude {
    pub use crate::conflict::Conflict;
    pub use crate::constraint::Constraint;
    pub use crate::diagnosis::Diagnosis;
    pub use crate::entity::{Entity, EntityId, EntityKind, PointRef};
    pub use crate::freedom::{EntityFreedom, Measure, Motion2, Motion3};
    pub use crate::numerics::{
        FailurePolicy, SolveOptions, SolveResult, SolveStatus, RESIDUAL_TOL,
    };
    pub use crate::sketch::Sketch;
    pub use crate::solver;
    pub use crate::space3d;
    pub use crate::status::{ConstraintStatus, EntityStatus, Status};
}
