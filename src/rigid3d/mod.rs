//! 3D rigid-pose constraint solver (assembly/mate kernel).
//!
//! Unknowns per body: translation `(tx, ty, tz)` plus incremental orientation
//! via quaternion manifold integration (`q ← normalize(q · dq)`) — 6 columns
//! per component. Every Jacobian row is analytic (translation columns ±I,
//! rotation columns via the `ω × r` linearization, direction rows via
//! `δd = ω × d`, orientation rows via the derivative of the rotation
//! logarithm). The solve and the diagnosis are the
//! shared pipeline of the other families, run over these columns: the
//! Newton core of [`crate::numerics`] steps a pose by adding the
//! translation and rotating the quaternion. A body that a `Fixed` constraint
//! pins in full is grounded and is not solved for.
//!
//! Constraint set: Fixed (± orientation), Coincident, Distance, Angle,
//! Parallel, Perpendicular, Concentric, PointOnPlane, Lock; joints between two
//! [`Frame`]s (revolute, prismatic, cylindrical, ball, planar, universal,
//! screw), and Drive, Limit, Gear and Rack of their [`Coordinate`]s; mates
//! between two [`Face`]s.
//!
//! A [`Motion`] moves an assembly the way it would move itself: driven by its
//! joints or by any value, and dragged by its parts.
//!
//! This family is deliberately at the *constraint-system* level: a host
//! (e.g. an assembly layer) resolves geometric references to body-local
//! points/directions first and then translates them into [`Constraint`]s —
//! the solver never sees BRep or document types.

mod centred;
pub mod collide;
mod constraint;
pub mod diagnosis;
mod equations;
pub mod group;
mod joint;
mod mate;
mod mirror;
mod motion;
pub mod profile;
mod solver;

pub use crate::alternatives::assembly_alternatives;
pub use collide::{clearance, interference, Clearance, Interference, Mesh, Shape};
pub use constraint::{
    AssemblyError, ComponentId, Constraint, ConstraintKind, ConstraintSystem, ConstraintType,
};
pub use diagnosis::{
    advise as advise_assembly, auto_dimensions as assembly_auto_dimensions,
    conflicts as assembly_conflicts, derivatives as assembly_derivatives,
    diagnose as diagnose_assembly, freedoms as assembly_freedoms, mobility as assembly_mobility,
    sensitivities as assembly_sensitivities, status as assembly_status,
    what_if as assembly_what_if, AssemblyWhatIf, CONSIST_TOL, PARTIAL_TOL, RANK_REL_TOL,
};
pub(crate) use equations::pack as pack_poses;
pub use group::{GroupError, Inserted, Member, SubAssembly};
pub use joint::{Coordinate, Frame, Joint};
pub use mate::{Face, Relation};
pub use motion::{Cursor, DriveFrame, Grip, Motion};
#[allow(deprecated)]
pub use solver::SolveOptions;
pub use solver::{assembly_solve_variants, ConstraintSolver, PoseSolveOptions, PoseSolveResult};

/// 3D point (alias for `glam::DVec3`).
pub type Point3 = glam::DVec3;
