//! Newton-Raphson GCS solver for 3D geometric constraints.
//!
//! A thin family adapter, exactly like the 2D solver: the 3D constraint set
//! contributes the residuals and the analytic Jacobian rows; the
//! decomposition and the per-component solve are the shared pipeline of
//! the crate-internal `system` module over the Newton core of [`crate::numerics`]. What is
//! specific to this family is the plane representation, which is pinned to
//! a unit normal around every solve.
//!
//! The solve runs PER CONNECTED COMPONENT of the constraint graph
//! ([`crate::space3d::graph`]). A full solve is therefore the composition
//! of independent component solves, and a localized (incremental) re-solve
//! iterates only the components an edit landed in — untouched components
//! keep their parameters bitwise.

use std::borrow::Cow;
use std::collections::BTreeMap;

use glam::DVec3;

use crate::edit::ConstraintState;
use crate::expression::Expr;
use crate::limits::Range;
use crate::numerics::{CoreOptions, FailurePolicy, SolveOptions, SolveResult, SolveStatus};
use crate::space3d::constraint::SpaceConstraint;
use crate::space3d::diagnosis::SpaceGauge;
use crate::space3d::entity::{SpaceEntity, SpaceEntityId, SpaceEntityKind};
use crate::system::{self, Equations, Parts, SparseRow};
use crate::variables::{self, Given};

pub use crate::numerics::{FD_H, MAX_ITER, PIVOT_TOL, RESIDUAL_TOL, SOLVER_NORM_TOL};

/// The row of the Jacobian of the one-equation constraint `c` at `params`.
pub(crate) fn row_of(entities: &[SpaceEntity], params: &[f64], c: &SpaceConstraint) -> SparseRow {
    let one = [c.clone()];
    let mut rows: Vec<SparseRow> = vec![Vec::new()];
    SpaceEquations::new(entities, &one).jacobian(0, params, &mut rows);
    rows.pop().expect("one row")
}

/// What a constraint slot is to a solve, as a 2D one's is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Role {
    /// Suppressed or removed.
    Off,
    Equation,
    /// An equation with an expression for its value, all of it given.
    Given,
    /// One with an unknown variable in it.
    Open,
    /// See [`crate::limits`].
    Limit,
}

/// What the slots of a list of 3D constraints are to a solve, worked out once
/// from their states, ranges and expressions (see [`crate::variables`]).
#[derive(Clone, Default)]
pub(crate) struct Put {
    /// The role of each slot; a slot beyond the end of this list is an
    /// equation.
    roles: Vec<Role>,
    /// The expression of each dimension slot that has one, with what is given
    /// put in: a number, when that is all of it. None for a slot beyond the
    /// end.
    expressions: Vec<Option<Expr>>,
    /// The variables that are given a value.
    pub(crate) given: Given,
}

impl Put {
    /// Of `constraints` in the states `states` (a slot beyond the end active),
    /// those with a range in `ranges` limits, those with an expression in
    /// `expressions` the value that comes to.
    pub(crate) fn of(
        constraints: &[SpaceConstraint],
        states: &[ConstraintState],
        ranges: &[Option<Range>],
        expressions: &[Option<Expr>],
    ) -> Self {
        let role = |index: usize| match states.get(index) {
            Some(ConstraintState::Suppressed | ConstraintState::Removed) => Role::Off,
            _ if matches!(ranges.get(index), Some(Some(_))) => Role::Limit,
            _ => Role::Equation,
        };
        let mut put = Self {
            roles: (0..constraints.len()).map(role).collect(),
            ..Self::default()
        };
        if expressions.iter().any(Option::is_some) {
            let values = (constraints.iter().enumerate()).filter_map(|(slot, c)| match c {
                SpaceConstraint::VariableValue { variable, value } => {
                    Some((slot, *variable, *value))
                }
                _ => None,
            });
            let equation = |slot: usize| put.roles[slot] == Role::Equation;
            put.given = variables::given_by(values, expressions, equation);
            let worth = |v: SpaceEntityId| put.given.get(&v).map(|&(value, _)| value);
            put.expressions = (expressions.iter())
                .map(|e| e.as_ref().map(|e| e.with(&worth)))
                .collect();
            for (role, e) in put.roles.iter_mut().zip(&put.expressions) {
                *role = match (*role, e) {
                    (Role::Equation, Some(Expr::Number(_))) => Role::Given,
                    (Role::Equation, Some(_)) => Role::Open,
                    (role, _) => role,
                };
            }
        }
        put
    }
}

/// The 3D constraint list as the pipeline's [`Equations`].
#[derive(Clone)]
pub(crate) struct SpaceEquations<'a> {
    pub(crate) entities: &'a [SpaceEntity],
    constraints: &'a [SpaceConstraint],
    /// What each slot is to a solve.
    put: Cow<'a, Put>,
    /// The range of each dimension slot that is to stay in one; none for a
    /// slot beyond the end of this list.
    ranges: &'a [Option<Range>],
    /// Whether the limits (see [`crate::limits`]) are in: each is then an
    /// equation while it is passed. Without them they are none at all.
    limited: bool,
}

impl<'a> SpaceEquations<'a> {
    /// Every constraint in the list is enforced.
    pub(crate) fn new(entities: &'a [SpaceEntity], constraints: &'a [SpaceConstraint]) -> Self {
        Self::with_states(entities, constraints, &[], &[], &[])
    }

    /// Only the constraints whose slot is [`ConstraintState::Active`] are
    /// enforced. A suppressed or removed one contributes no equation and
    /// keeps its index. A dimension that has a range in `ranges` is a limit
    /// rather than an equation, and one that has an expression in
    /// `expressions` has the value that comes to (see [`crate::variables`]).
    pub(crate) fn with_states(
        entities: &'a [SpaceEntity],
        constraints: &'a [SpaceConstraint],
        states: &[ConstraintState],
        ranges: &'a [Option<Range>],
        expressions: &[Option<Expr>],
    ) -> Self {
        let put = Put::of(constraints, states, ranges, expressions);
        Self {
            entities,
            constraints,
            put: Cow::Owned(put),
            ranges,
            limited: false,
        }
    }

    /// The same as [`SpaceEquations::with_states`] with what the slots are
    /// worked out already (`put`, of these constraints and `ranges`).
    pub(crate) fn with_put(
        entities: &'a [SpaceEntity],
        constraints: &'a [SpaceConstraint],
        put: &'a Put,
        ranges: &'a [Option<Range>],
    ) -> Self {
        Self {
            entities,
            constraints,
            put: Cow::Borrowed(put),
            ranges,
            limited: false,
        }
    }

    /// The same with the limits in.
    pub(crate) fn with_limits(mut self) -> Self {
        self.limited = true;
        self
    }

    /// What the parameters of its entities store twice.
    pub(crate) fn gauge(&self) -> SpaceGauge<'a> {
        SpaceGauge {
            entities: self.entities,
        }
    }

    fn range(&self, index: usize) -> Option<&Range> {
        self.ranges.get(index)?.as_ref()
    }

    fn role(&self, index: usize) -> Role {
        self.put.roles.get(index).copied().unwrap_or(Role::Equation)
    }

    fn is_active(&self, index: usize) -> bool {
        match self.role(index) {
            Role::Off => false,
            Role::Equation | Role::Given | Role::Open => true,
            Role::Limit => self.limited,
        }
    }

    /// Whether slot `index` has an unknown variable in its value.
    pub(crate) fn is_open(&self, index: usize) -> bool {
        self.role(index) == Role::Open
    }

    /// Whether some slot has an expression for its value.
    pub(crate) fn has_expressions(&self) -> bool {
        !self.put.expressions.is_empty()
    }

    /// The variables that are given a value: that, and the slot that gives
    /// it.
    pub(crate) fn given(&self) -> &Given {
        &self.put.given
    }

    /// The limits, kept or not, that are to be.
    pub(crate) fn limits(&self) -> impl Iterator<Item = usize> + '_ {
        (0..self.constraints.len()).filter(|&i| self.role(i) == Role::Limit)
    }

    /// The expression of constraint `index`, with what is given put in.
    fn expression(&self, index: usize) -> Option<&Expr> {
        self.put.expressions.get(index)?.as_ref()
    }

    /// What the variable `v` is worth in `params`.
    fn stored(&self, v: SpaceEntityId, params: &[f64]) -> f64 {
        params[self.entities[v].param(0)]
    }

    /// The value of dimension `index`, with the variables that are not given
    /// as they are in `params`.
    pub(crate) fn value(&self, index: usize, params: &[f64]) -> Option<f64> {
        match self.expression(index) {
            Some(e) => Some(e.value(&|v| self.stored(v, params))),
            None => self.constraints[index].value(),
        }
    }

    /// Constraint `index` with its value at `params` (see
    /// [`SpaceEquations::value`]).
    fn at(&self, index: usize, params: &[f64]) -> Cow<'_, SpaceConstraint> {
        let mut c = Cow::Borrowed(&self.constraints[index]);
        if self.expression(index).is_some() {
            let value = self.value(index, params);
            c.to_mut().set_value(value.unwrap_or(f64::NAN));
        }
        c
    }

    /// The derivative of the residual of equation `row` of constraint `index`
    /// over its value, when it is an equation that has one.
    pub(crate) fn driven_slope(&self, index: usize, row: usize, params: &[f64]) -> Option<f64> {
        let c = self.at(index, params);
        (!matches!(self.role(index), Role::Off | Role::Limit) && c.value().is_some())
            .then(|| c.value_slope(row, params, self.entities))
    }

    /// The derivatives of the equations of constraint `index` over the unknown
    /// variables its value depends on: of which equation, over which
    /// parameter.
    fn by_variables(&self, index: usize, params: &[f64], out: &mut dyn FnMut(usize, usize, f64)) {
        let Some(e) = self.expression(index) else {
            return;
        };
        let c = self.at(index, params);
        let of = |v: SpaceEntityId| self.stored(v, params);
        for row in 0..c.equation_count(self.entities) {
            let slope = c.value_slope(row, params, self.entities);
            e.gradient(&of, slope, &mut |v, by| {
                out(row, self.entities[v].param(0), by)
            });
        }
    }

    /// The parameters of the unknown variables in the constraints `group`,
    /// and what each costs to move ([`variables::cost`]).
    pub(crate) fn variable_costs(
        &self,
        group: impl Iterator<Item = usize>,
        params: &[f64],
    ) -> BTreeMap<usize, f64> {
        let mut slopes = BTreeMap::new();
        for index in group.filter(|&c| self.is_active(c)) {
            self.by_variables(index, params, &mut |_, param, by| {
                let slope: &mut f64 = slopes.entry(param).or_default();
                *slope = slope.max(by.abs());
            });
        }
        slopes
            .values_mut()
            .for_each(|slope| *slope = variables::cost(*slope));
        slopes
    }

    /// What unknown variables in the value of open constraint `index` are set
    /// by before a solve (see [`variables::settle_differences`]): its
    /// expression less what the dimension measures, or less the variable a
    /// [`SpaceConstraint::VariableValue`] is of.
    fn settling(&self, index: usize, params: &[f64]) -> Option<Expr> {
        let e = self.expression(index)?.clone();
        let c = &self.constraints[index];
        if let SpaceConstraint::VariableValue { variable, .. } = c {
            return Some(e - Expr::var(*variable));
        }
        Some(e - c.measure(params, self.entities)?)
    }

    /// The equation that holds limit `index` to the end it has passed, if it
    /// has. (An angle in space is no more than a half turn, and does not go
    /// round: its range has ends.)
    pub(crate) fn held(&self, index: usize, params: &[f64]) -> Option<SpaceConstraint> {
        let c = &self.constraints[index];
        let end = self
            .range(index)?
            .passed(c.measure(params, self.entities)?, false)?;
        let mut held = c.clone();
        held.set_value(end);
        Some(held)
    }

    /// How far limit `index` is passed.
    pub(crate) fn passed_by(&self, index: usize, params: &[f64]) -> f64 {
        let mut out = [0.0];
        if let Some(held) = self.held(index, params) {
            held.residuals(params, self.entities, &mut out);
        }
        out[0]
    }
}

impl Equations for SpaceEquations<'_> {
    fn constraint_count(&self) -> usize {
        self.constraints.len()
    }

    /// The size of a component, as the 2D family has it: the larger side of
    /// the box around the entities its active constraints act on, round ones
    /// taken whole (a sphere, a circle, a cylinder's section, a torus about
    /// its centre). A plane is no place (its offset is from the origin), nor
    /// is a direction or an angle.
    fn length_scale(&self, group: &[usize], params: &[f64], enough: f64) -> Option<f64> {
        let (mut lo, mut hi) = (DVec3::INFINITY, DVec3::NEG_INFINITY);
        let mut size = f64::NEG_INFINITY;
        for &index in group {
            if !self.is_active(index) {
                continue;
            }
            for (id, _) in self.constraints[index].references() {
                let Some(e) = self.entities.get(id) else {
                    continue;
                };
                let at = |k: usize| {
                    DVec3::new(
                        params[e.param(k)],
                        params[e.param(k + 1)],
                        params[e.param(k + 2)],
                    )
                };
                let radius = |k: usize| params[e.param(k)].abs();
                let mut add = |c: DVec3, r: f64| {
                    lo = lo.min(c - DVec3::splat(r));
                    hi = hi.max(c + DVec3::splat(r));
                };
                match e.kind {
                    SpaceEntityKind::SpacePoint
                    | SpaceEntityKind::Cone
                    | SpaceEntityKind::Frame => add(at(0), 0.0),
                    SpaceEntityKind::SpaceLine => {
                        add(at(0), 0.0);
                        add(at(3), 0.0);
                    }
                    SpaceEntityKind::Sphere
                    | SpaceEntityKind::SpaceCircle
                    | SpaceEntityKind::SpaceArc => add(at(0), radius(3)),
                    SpaceEntityKind::Cylinder => add(at(0), radius(6)),
                    SpaceEntityKind::Torus => add(at(0), radius(6) + radius(7)),
                    SpaceEntityKind::SpaceSpline | SpaceEntityKind::Surface => {
                        for k in 0..e.control_point_count {
                            add(at(3 * k), 0.0);
                        }
                    }
                    // (A number is no place either.)
                    SpaceEntityKind::Plane | SpaceEntityKind::Variable => {}
                }
            }
            size = (hi - lo).max_element();
            if size >= enough {
                break;
            }
        }
        size.is_finite().then_some(size)
    }

    fn equation_count(&self, index: usize) -> usize {
        if self.is_active(index) {
            self.constraints[index].equation_count(self.entities)
        } else {
            0
        }
    }

    fn residuals(&self, index: usize, params: &[f64], out: &mut [f64]) {
        if !self.is_active(index) {
            return;
        }
        match self.role(index) {
            Role::Limit => out[0] = self.passed_by(index, params),
            Role::Given | Role::Open => {
                self.at(index, params).residuals(params, self.entities, out);
            }
            _ => self.constraints[index].residuals(params, self.entities, out),
        }
    }

    fn step_scales(&self, group: &[usize], columns: &[usize], params: &[f64]) -> Option<Vec<f64>> {
        if !self.has_expressions() {
            return None;
        }
        let costs = self.variable_costs(group.iter().copied(), params);
        let scale = |column| costs.get(column).map_or(1.0, |cost| 1.0 / cost);
        (!costs.is_empty()).then(|| columns.iter().map(scale).collect())
    }

    fn branch_witnesses(&self, index: usize, params: &[f64], out: &mut Vec<f64>) {
        if !self.is_active(index) {
            return;
        }
        // Scale-free quantities, as in the 2D family: a ratio of lengths
        // of the same geometry, or the cosine of an angle between unit
        // directions. Degenerate geometry gives zero, which is no side.
        let line_direction = |line: SpaceEntityId| {
            let e = &self.entities[line];
            DVec3::new(
                params[e.param(3)] - params[e.param(0)],
                params[e.param(4)] - params[e.param(1)],
                params[e.param(5)] - params[e.param(2)],
            )
            .normalize_or_zero()
        };
        let plane_normal = |plane: SpaceEntityId| {
            let e = &self.entities[plane];
            DVec3::new(params[e.param(0)], params[e.param(1)], params[e.param(2)])
                .normalize_or_zero()
        };
        // Only a cylinder has an axis; a sphere, which the same
        // constraints accept, has none and nothing to turn over.
        let axis_direction = |id: SpaceEntityId| {
            let e = &self.entities[id];
            if e.kind != SpaceEntityKind::Cylinder {
                return DVec3::ZERO;
            }
            DVec3::new(params[e.param(3)], params[e.param(4)], params[e.param(5)])
                .normalize_or_zero()
        };
        let radius_of = |id: SpaceEntityId, offset: usize| params[self.entities[id].param(offset)];
        let over = |value: f64, scale: f64| {
            if scale > 0.0 {
                value / scale
            } else {
                0.0
            }
        };
        // Of two round things that touch: the sign of either radius (the
        // equation holds on through a radius of nothing, out to a negative
        // one), and on the inside which of them is in the other, which it
        // holds for either way.
        let mut touching = |r1: f64, r2: f64, external: bool| {
            let both = r1.abs() + r2.abs();
            out.extend([over(r1, both), over(r2, both)]);
            if !external {
                out.push(over(r1 - r2, both));
            }
        };

        match self.constraints[index] {
            SpaceConstraint::SphereTangent { s1, s2, external }
                if self.entities[s1].kind == SpaceEntityKind::Sphere
                    && self.entities[s2].kind == SpaceEntityKind::Sphere =>
            {
                touching(radius_of(s1, 3), radius_of(s2, 3), external);
            }
            SpaceConstraint::CircleCircleTangent { c1, c2, external } => {
                touching(radius_of(c1, 3), radius_of(c2, 3), external);
            }
            SpaceConstraint::CylinderTangent { c1, c2, external }
                if self.entities[c1].kind == SpaceEntityKind::Cylinder
                    && self.entities[c2].kind == SpaceEntityKind::Cylinder =>
            {
                touching(radius_of(c1, 6), radius_of(c2, 6), external);
            }
            // Which side of the plane the sphere sits on: the signed
            // distance from its centre to the plane over its radius, which
            // a satisfied tangency makes ±1.
            SpaceConstraint::PlaneTangentToSphere { plane, sphere } => {
                let e = &self.entities[sphere];
                let centre = DVec3::new(params[e.param(0)], params[e.param(1)], params[e.param(2)]);
                let p = &self.entities[plane];
                let offset = params[p.param(3)];
                out.push(over(
                    plane_normal(plane).dot(centre) - offset,
                    radius_of(sphere, 3),
                ));
            }
            // Parallel either way round: a line, a plane's normal or a
            // cylinder's axis that turns end for end satisfies the same
            // equation and is not the same configuration.
            SpaceConstraint::LineParallelLine(a, b) => {
                out.push(line_direction(a).dot(line_direction(b)))
            }
            SpaceConstraint::PlaneParallel(a, b) => out.push(plane_normal(a).dot(plane_normal(b))),
            SpaceConstraint::LineParallelToDir { line, dx, dy, dz } => {
                out.push(line_direction(line).dot(DVec3::new(dx, dy, dz).normalize_or_zero()))
            }
            SpaceConstraint::LinePerpendicularPlane { line, plane } => {
                out.push(line_direction(line).dot(plane_normal(plane)))
            }
            SpaceConstraint::PlaneNormal {
                plane, nx, ny, nz, ..
            } => out.push(plane_normal(plane).dot(DVec3::new(nx, ny, nz).normalize_or_zero())),
            SpaceConstraint::Concentric3D(a, b) => {
                let (da, db) = (axis_direction(a), axis_direction(b));
                if da != DVec3::ZERO && db != DVec3::ZERO {
                    out.push(da.dot(db));
                }
            }
            // The rest hold on one connected set: distances, lengths,
            // radii, coincidences, points on lines, planes, spheres,
            // cylinders and circles, lines touching circles, equal lengths
            // and radii, lines in or parallel to a plane, and the three
            // angles — an angle between two directions in space has no
            // sense to turn over, since there is no third direction to
            // measure it against.
            _ => {}
        }
    }

    fn jacobian(&self, index: usize, params: &[f64], out: &mut [SparseRow]) {
        if !self.is_active(index) {
            return;
        }
        let c = &self.constraints[index];
        match self.role(index) {
            Role::Given | Role::Open => {
                self.at(index, params).jacobian(params, self.entities, out);
                self.by_variables(index, params, &mut |row, param, by| {
                    out[row].push((param, by))
                });
                return;
            }
            Role::Limit => {}
            _ => {
                c.jacobian(params, self.entities, out);
                return;
            }
        }
        // A limit lists every parameter it could depend on, whether it is
        // passed or not (see `crate::limits::jacobian`).
        match self.held(index, params) {
            Some(held) => held.jacobian(params, self.entities, out),
            None => {
                let from = out[0].len();
                c.jacobian(params, self.entities, out);
                out[0][from..].iter_mut().for_each(|entry| entry.1 = 0.0);
            }
        }
    }
}

/// The plane gauge fix: rescale `(nx, ny, nz, d)` to a unit normal (scaling
/// the offset with it).
///
/// Uniform scaling of `(n, d)` leaves every constraint residual unchanged
/// (plane equations are homogeneous in the pair; oriented quantities divide
/// by `|n|`), so the 3D plane has three physical degrees of freedom — two
/// orientation plus one offset — while its storage has four parameters. The
/// extra direction is pure gauge. Pinning the representation to `|n| = 1`
/// keeps iterates and diagnosis well-conditioned; constraints that read the
/// plane through normalized quantities are unaffected.
///
/// Planes with any fixed parameter are left untouched: normalization would
/// move a masked value, breaking the fix mask contract.
pub fn normalize_planes(params: &mut [f64], entities: &[SpaceEntity], fixed: &[bool]) {
    for e in entities {
        if e.kind == SpaceEntityKind::Frame {
            wrap_turn(params, e, fixed);
        }
        if e.kind != SpaceEntityKind::Plane {
            continue;
        }
        let idx = [e.param(0), e.param(1), e.param(2), e.param(3)];
        if idx.iter().any(|&i| fixed.get(i).copied().unwrap_or(true)) {
            continue;
        }
        normalize_plane_at(params, idx);
    }
}

/// [`normalize_planes`] restricted to the planes that own at least one
/// parameter in `touched` — the incremental-solve form that leaves
/// unselected components bitwise untouched.
pub fn normalize_planes_touched(
    params: &mut [f64],
    entities: &[SpaceEntity],
    fixed: &[bool],
    touched: &[usize],
) {
    let mut is_touched = vec![false; params.len()];
    for &p in touched {
        if let Some(flag) = is_touched.get_mut(p) {
            *flag = true;
        }
    }
    for e in entities {
        if e.kind == SpaceEntityKind::Frame && (3..6).any(|k| is_touched[e.param(k)]) {
            wrap_turn(params, e, fixed);
        }
        if e.kind != SpaceEntityKind::Plane {
            continue;
        }
        let idx = [e.param(0), e.param(1), e.param(2), e.param(3)];
        if !idx.iter().any(|&i| is_touched[i]) {
            continue;
        }
        if idx.iter().any(|&i| fixed.get(i).copied().unwrap_or(true)) {
            continue;
        }
        normalize_plane_at(params, idx);
    }
}

/// The turns of the workplanes' frames, each as the same turn by no more
/// than a half turn (see `wrap_turn`): what [`normalize_planes`] does to them,
/// alone.
pub(crate) fn wrap_turns(params: &mut [f64], entities: &[SpaceEntity], fixed: &[bool]) {
    for e in entities {
        if e.kind == SpaceEntityKind::Frame {
            wrap_turn(params, e, fixed);
        }
    }
}

/// The turn of a workplane's frame (see [`SpaceEntityKind::Frame`]) as the
/// same turn by no more than a half turn, where its rotation vector is well
/// away from a full turn, at which a step of it says nothing of the turn.
/// Left as it is when any of it is held.
fn wrap_turn(params: &mut [f64], e: &SpaceEntity, fixed: &[bool]) {
    let idx = [e.param(3), e.param(4), e.param(5)];
    if idx.iter().any(|&i| fixed.get(i).copied().unwrap_or(true)) {
        return;
    }
    let w = glam::DVec3::new(params[idx[0]], params[idx[1]], params[idx[2]]);
    let angle = w.length();
    if angle.is_finite() && angle > std::f64::consts::PI {
        let wrapped = w
            * (1.0
                - std::f64::consts::TAU / angle
                    * ((angle + std::f64::consts::PI) / std::f64::consts::TAU).floor());
        for (k, &i) in idx.iter().enumerate() {
            params[i] = wrapped[k];
        }
    }
}

fn normalize_plane_at(params: &mut [f64], idx: [usize; 4]) {
    let (nx, ny, nz, d) = (
        params[idx[0]],
        params[idx[1]],
        params[idx[2]],
        params[idx[3]],
    );
    let len = (nx * nx + ny * ny + nz * nz).sqrt();
    // Skip the division when the representation is already unit to
    // roundoff: re-normalizing an already normalized plane would perturb
    // the last bits and break the bitwise warm-start idempotence.
    if len > SOLVER_NORM_TOL && (len - 1.0).abs() > 1.0e-12 {
        let inv = 1.0 / len;
        params[idx[0]] = nx * inv;
        params[idx[1]] = ny * inv;
        params[idx[2]] = nz * inv;
        params[idx[3]] = d * inv;
    }
}

/// Run the 3D GCS solver over every connected component of the constraint
/// graph.
///
/// - `params`: full parameter vector (modified in-place for free params).
/// - `fixed`: mask — `fixed[i] == true` means `params[i]` is held constant.
/// - `entities`: entity metadata (for constraint evaluation).
/// - `constraints`: list of 3D constraints.
///
/// Uses the default [`SolveOptions`]: a component that does not converge
/// gets its starting parameters back (see
/// [`FailurePolicy`]). Planes are still
/// left in their normalized `(unit normal, offset)` representation, which
/// describes the same plane.
pub fn solve_space(
    params: &mut [f64],
    fixed: &[bool],
    entities: &[SpaceEntity],
    constraints: &[SpaceConstraint],
) -> SolveResult {
    solve_space_with(
        params,
        fixed,
        entities,
        constraints,
        &SolveOptions::default(),
    )
}

/// [`solve_space`] with explicit [`SolveOptions`].
pub fn solve_space_with(
    params: &mut [f64],
    fixed: &[bool],
    entities: &[SpaceEntity],
    constraints: &[SpaceConstraint],
    options: &SolveOptions,
) -> SolveResult {
    // Gauge fix before iterating: the solver's variable space is the
    // (unit normal, offset) representation.
    normalize_planes(params, entities, fixed);
    let components = crate::space3d::graph::constraint_components(params, entities, constraints);
    solve_components_with(
        params,
        fixed,
        entities,
        constraints,
        &components,
        None,
        options,
    )
}

/// Solve only the selected connected components (`only` holds ordinals
/// into `components`; `None` selects all). Unselected components are not
/// iterated and their parameters are not touched — the localized-solving
/// entry point behind incremental re-solve (3D-0).
pub fn solve_components(
    params: &mut [f64],
    fixed: &[bool],
    entities: &[SpaceEntity],
    constraints: &[SpaceConstraint],
    components: &[Vec<usize>],
    only: Option<&[usize]>,
) -> SolveResult {
    solve_components_with(
        params,
        fixed,
        entities,
        constraints,
        components,
        only,
        &SolveOptions::default(),
    )
}

/// [`solve_components`] with explicit [`SolveOptions`].
///
/// The reported status is the most severe one among the solved components;
/// the failure policy applies to each component separately.
pub fn solve_components_with(
    params: &mut [f64],
    fixed: &[bool],
    entities: &[SpaceEntity],
    constraints: &[SpaceConstraint],
    components: &[Vec<usize>],
    only: Option<&[usize]>,
    options: &SolveOptions,
) -> SolveResult {
    solve_equations(
        &SpaceEquations::new(entities, constraints),
        params,
        fixed,
        Parts::Given(components),
        only,
        options,
    )
}

/// [`solve_components_with`] over an equation view, which is how a sketch
/// leaves its suppressed and removed constraints out.
pub(crate) fn solve_equations(
    eqs: &SpaceEquations<'_>,
    params: &mut [f64],
    fixed: &[bool],
    parts: Parts<'_>,
    only: Option<&[usize]>,
    options: &SolveOptions,
) -> SolveResult {
    let signature = crate::branch::of_system(eqs, params);
    let mut result = solve_within(eqs, params, fixed, parts, only, options);
    // On another branch than it started on: a tangency to the other side
    // of its plane, an axis turned end for end (see [`crate::branch`]).
    // The solution found is kept; it is a drag that puts such a thing
    // back.
    crate::branch::flag_turn_over(eqs, params, &signature, &mut result.status);
    result
}

/// Solves the components `components` (those `only` names, or all) of `eqs`.
/// Where one has unknown variables they start from what the geometry has
/// (see [`crate::variables`]), and go back to what they were with it if that
/// solve fails, as a 2D sketch's do.
fn solve_settled(
    eqs: &SpaceEquations<'_>,
    params: &mut [f64],
    fixed: &[bool],
    parts: Parts<'_>,
    only: Option<&[usize]>,
    options: &SolveOptions,
) -> SolveResult {
    let entities = eqs.entities;
    let components = parts.components();
    let selected = || (0..components.len()).filter(|o| only.is_none_or(|s| s.contains(o)));
    let is_open = |o: &usize| components[*o].iter().any(|&c| eqs.is_open(c));
    let open: Vec<usize> = if eqs.has_expressions() {
        selected().filter(is_open).collect()
    } else {
        Vec::new()
    };
    if open.is_empty() {
        return solve_space_components(eqs, entities, params, fixed, parts, only, options);
    }
    let rest: Vec<usize> = selected().filter(|o| !open.contains(o)).collect();
    let mut result =
        solve_space_components(eqs, entities, params, fixed, parts, Some(&rest), options);
    let param_of = |v: SpaceEntityId| entities[v].param(0);
    for ordinal in open {
        let slots = components[ordinal].iter().filter(|&&c| eqs.is_open(c));
        let differences = slots.filter_map(|&c| eqs.settling(c, params)).collect();
        let core = CoreOptions::from(options);
        let were = variables::settle_differences(differences, params, fixed, &param_of, &core);
        let one = solve_space_components(
            eqs,
            entities,
            params,
            fixed,
            parts,
            Some(&[ordinal]),
            options,
        );
        if !one.converged && options.on_failure == FailurePolicy::Restore {
            were.iter().for_each(|&(p, was)| params[p] = was);
        }
        result.absorb(&one);
    }
    result.residual = system::residual_rms(eqs, params);
    result
}

/// Solves the components `components` of `eqs`, in which the limits are not,
/// and goes on from there with the limits in where one has been passed (see
/// [`crate::limits`]); if that fails, once more from the start, as a 2D
/// sketch does. Of a localized solve (`only`) the limits that count are those
/// on what it solves. The branch is not watched.
pub(crate) fn solve_within(
    eqs: &SpaceEquations<'_>,
    params: &mut [f64],
    fixed: &[bool],
    parts: Parts<'_>,
    only: Option<&[usize]>,
    options: &SolveOptions,
) -> SolveResult {
    if eqs.limits().next().is_none() {
        return solve_settled(eqs, params, fixed, parts, only, options);
    }
    let start = params.to_vec();
    let mut result = solve_settled(eqs, params, fixed, parts, only, options);
    let components = parts.components();
    let limited = eqs.clone().with_limits();
    let solved = only.map(|only| {
        let groups = only.iter().filter_map(|&o| components.get(o));
        let mut all: Vec<usize> = groups.flatten().copied().collect();
        all.sort_unstable();
        system::touched_params(eqs, &all, params)
    });
    let counts = |limit: usize| {
        solved.as_ref().is_none_or(|solved| {
            let on = system::touched_params(&limited, &[limit], params);
            on.iter().any(|p| solved.binary_search(p).is_ok())
        })
    };
    let passed: Vec<usize> = (limited.limits())
        .filter(|&limit| limited.passed_by(limit, params) != 0.0 && counts(limit))
        .collect();
    if passed.is_empty() {
        return result;
    }
    let groups = system::components(&limited, params);
    for (ordinal, group) in groups.iter().enumerate() {
        if !group.iter().any(|c| passed.contains(c)) {
            continue;
        }
        let solve = |params: &mut [f64]| {
            solve_settled(
                &limited,
                params,
                fixed,
                Parts::Given(&groups),
                Some(&[ordinal]),
                options,
            )
        };
        let mut one = solve(params);
        if !one.converged {
            result.iterations += one.iterations;
            for p in system::touched_params(&limited, group, params) {
                params[p] = start[p];
            }
            one = solve(params);
        }
        result.absorb(&one);
    }
    result.residual = system::residual_rms(&limited, params);
    result
}

/// [`solve_equations`] of any equations on the 3D entities `entities`, the
/// branch not watched.
pub(crate) fn solve_space_components<E: Equations + ?Sized>(
    eqs: &E,
    entities: &[SpaceEntity],
    params: &mut [f64],
    fixed: &[bool],
    parts: Parts<'_>,
    only: Option<&[usize]>,
    options: &SolveOptions,
) -> SolveResult {
    let before: Vec<f64> = params.to_vec();
    // Plane representation is pinned only for the planes the solved
    // components touched (bitwise guarantee for untouched components).
    let mut result = system::solve_components(
        eqs,
        params,
        fixed,
        parts,
        only,
        &CoreOptions::from(options),
        |params, touched| normalize_planes_touched(params, entities, fixed, touched),
    );
    // A component that only met its equations by collapsing geometry has
    // not solved them: that component is a failed solve.
    reject_collapsed(
        eqs,
        entities,
        params,
        &before,
        parts.components(),
        only,
        &mut result,
        options,
    );
    result
}

/// Undo and fail the components whose solve collapsed a piece of
/// geometry: an entity that had a length, a normal, an axis or a radius
/// and now has none.
///
/// Every relation between two directions is stated as a cross product,
/// which the zero vector meets whatever it is crossed with, so a solve of
/// two contradictory plane normals used to "converge" in one iteration at
/// a residual of zero, on a plane with no normal at all. Such a
/// configuration is not a solution of anything the geometry stands for.
/// The component is put back where it started, as a failed solve is
/// (unless the options ask for [`FailurePolicy::KeepLast`]), and the
/// result says [`SolveStatus::Stalled`] — the system cannot be solved from
/// here. A piece that was already collapsed before the solve is left
/// alone: nothing was broken by this solve, and a host that authored it
/// that way keeps what it had.
#[allow(clippy::too_many_arguments)]
fn reject_collapsed<E: Equations + ?Sized>(
    eqs: &E,
    entities: &[SpaceEntity],
    params: &mut [f64],
    before: &[f64],
    components: &[Vec<usize>],
    only: Option<&[usize]>,
    result: &mut SolveResult,
    options: &SolveOptions,
) {
    let tiny = crate::space3d::entity::collapse_tolerance(params);
    let was_tiny = crate::space3d::entity::collapse_tolerance(before);
    let mut collapsed = false;
    for (ordinal, group) in components.iter().enumerate() {
        if only.is_some_and(|selected| !selected.contains(&ordinal)) {
            continue;
        }
        let touched = system::touched_params(eqs, group, params);
        if touched.is_empty() {
            continue;
        }
        let broke = entities.iter().any(|entity| {
            let range = entity.params();
            if !range.clone().any(|p| touched.binary_search(&p).is_ok()) {
                return false;
            }
            crate::space3d::entity::has_collapsed(entity.kind, &params[range.clone()], tiny)
                && !crate::space3d::entity::has_collapsed(entity.kind, &before[range], was_tiny)
        });
        if broke {
            collapsed = true;
            if options.on_failure == FailurePolicy::Restore {
                for &p in &touched {
                    params[p] = before[p];
                }
            }
        }
    }
    if collapsed {
        result.converged = false;
        result.status = result.status.max(SolveStatus::Stalled);
        result.residual = system::residual_rms(eqs, params);
    }
}

/// Residual report for the current parameters without iterating — the
/// return value of an incremental solve that selected no component (a warm
/// start already at a fixed point, or an edit that touches no constraint).
/// With nothing iterated, an unsatisfied state reports
/// [`SolveStatus::MaxIterations`] (a budget of zero iterations).
pub(crate) fn residual_report<E: Equations + ?Sized>(
    eqs: &E,
    params: &[f64],
    tolerance: f64,
) -> SolveResult {
    let residual = system::residual_rms(eqs, params);
    let converged = residual < tolerance;
    SolveResult {
        converged,
        residual,
        iterations: 0,
        status: if converged {
            SolveStatus::Converged
        } else {
            SolveStatus::MaxIterations
        },
        satisfied_level: 0,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::space3d::constraint::SpaceConstraint;
    use crate::space3d::entity::{SpaceEntity, SpaceEntityKind, SpacePointRef};

    #[test]
    fn fixed_point_3d() {
        let entities = vec![SpaceEntity::new(SpaceEntityKind::SpacePoint, 0)];
        let constraints = vec![SpaceConstraint::Fixed {
            point: SpacePointRef::Point(0),
            x: 1.0,
            y: 2.0,
            z: 3.0,
        }];
        let mut params = vec![10.0_f64, 20.0, 30.0];
        let fixed = vec![false, false, false];

        let result = solve_space(&mut params, &fixed, &entities, &constraints);
        assert!(result.converged, "not converged: {}", result.residual);
        assert!((params[0] - 1.0).abs() < 1e-7);
        assert!((params[1] - 2.0).abs() < 1e-7);
        assert!((params[2] - 3.0).abs() < 1e-7);
    }

    #[test]
    fn coincident_3d() {
        let entities = vec![
            SpaceEntity::new(SpaceEntityKind::SpacePoint, 0),
            SpaceEntity::new(SpaceEntityKind::SpacePoint, 3),
        ];
        let constraints = vec![
            SpaceConstraint::Fixed {
                point: SpacePointRef::Point(0),
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            SpaceConstraint::Coincident(SpacePointRef::Point(0), SpacePointRef::Point(1)),
        ];
        let mut params = vec![0.0, 0.0, 0.0, 5.0, 5.0, 5.0];
        let fixed = vec![true, true, true, false, false, false];

        let result = solve_space(&mut params, &fixed, &entities, &constraints);
        assert!(result.converged, "not converged: {}", result.residual);
        assert!((params[3] - 0.0).abs() < 1e-7);
        assert!((params[4] - 0.0).abs() < 1e-7);
        assert!((params[5] - 0.0).abs() < 1e-7);
    }

    #[test]
    fn point_distance_3d() {
        let entities = vec![
            SpaceEntity::new(SpaceEntityKind::SpacePoint, 0),
            SpaceEntity::new(SpaceEntityKind::SpacePoint, 3),
        ];
        let constraints = vec![
            SpaceConstraint::Fixed {
                point: SpacePointRef::Point(0),
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            SpaceConstraint::PointDistance {
                p1: SpacePointRef::Point(0),
                p2: SpacePointRef::Point(1),
                distance: 5.0,
            },
        ];
        let mut params = vec![0.0, 0.0, 0.0, 3.0, 4.0, 0.0];
        let fixed = vec![true, true, true, false, false, false];

        let result = solve_space(&mut params, &fixed, &entities, &constraints);
        assert!(result.converged, "not converged: {}", result.residual);
        let dx = params[3];
        let dy = params[4];
        let dz = params[5];
        let dist = (dx * dx + dy * dy + dz * dz).sqrt();
        assert!((dist - 5.0).abs() < 1e-7, "distance = {dist}");
    }

    #[test]
    fn point_on_plane() {
        let entities = vec![
            SpaceEntity::new(SpaceEntityKind::SpacePoint, 0),
            SpaceEntity::new(SpaceEntityKind::Plane, 3),
        ];
        // Plane: z = 10 (normal = (0,0,1), d = 10)
        // Fix the plane params and point x,y, leave z free for PointOnPlane to solve.
        let constraints = vec![SpaceConstraint::PointOnPlane {
            point: SpacePointRef::Point(0),
            plane: 1,
        }];
        let mut params = vec![1.0, 2.0, 0.0, 0.0, 0.0, 1.0, 10.0];
        // Fix plane params (indices 3-6) and point x,y (indices 0,1); z (index 2) is free.
        let fixed = vec![false, false, false, true, true, true, true];

        let result = solve_space(&mut params, &fixed, &entities, &constraints);
        assert!(result.converged, "not converged: {}", result.residual);
        assert!(
            (params[2] - 10.0).abs() < 1e-7,
            "z should be 10, got {}",
            params[2]
        );
    }

    #[test]
    fn line_length_3d() {
        let entities = vec![SpaceEntity::new(SpaceEntityKind::SpaceLine, 0)];
        let constraints = vec![
            SpaceConstraint::Fixed {
                point: SpacePointRef::LineStart(0),
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            SpaceConstraint::LineLength {
                line: 0,
                length: 3.0,
            },
        ];
        let mut params = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        let fixed = vec![true, true, true, false, false, false];

        let result = solve_space(&mut params, &fixed, &entities, &constraints);
        assert!(result.converged, "not converged: {}", result.residual);
        let dx = params[3];
        let dy = params[4];
        let dz = params[5];
        let len = (dx * dx + dy * dy + dz * dz).sqrt();
        assert!((len - 3.0).abs() < 1e-7, "length = {len}");
    }

    #[test]
    fn sphere_tangent_external() {
        let entities = vec![
            SpaceEntity::new(SpaceEntityKind::Sphere, 0),
            SpaceEntity::new(SpaceEntityKind::Sphere, 4),
        ];
        let constraints = vec![
            SpaceConstraint::Fixed {
                point: SpacePointRef::SphereCenter(0),
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            SpaceConstraint::SphereRadius {
                sphere: 0,
                radius: 2.0,
            },
            SpaceConstraint::SphereRadius {
                sphere: 1,
                radius: 1.0,
            },
            SpaceConstraint::Fixed {
                point: SpacePointRef::SphereCenter(1),
                x: 5.0,
                y: 0.0,
                z: 0.0,
            },
            SpaceConstraint::SphereTangent {
                s1: 0,
                s2: 1,
                external: true,
            },
        ];
        let mut params = vec![0.0, 0.0, 0.0, 2.0, 5.0, 0.0, 0.0, 1.0];
        // Fix sphere 0 center + radius, sphere 1 center + radius
        let fixed = vec![true, true, true, true, true, true, true, true];

        let result = solve_space(&mut params, &fixed, &entities, &constraints);
        // All params fixed → nothing to solve, and it must not panic. The
        // spheres sit 5 apart with radii 2 and 1, so the tangency does not
        // hold; 0.1.0 reported this as converged, now it says what it is.
        assert!(!result.converged);
        assert_eq!(result.status, SolveStatus::Stalled);
        assert_eq!(result.iterations, 0);
        assert_eq!(params, vec![0.0, 0.0, 0.0, 2.0, 5.0, 0.0, 0.0, 1.0]);
    }

    #[test]
    fn line_perpendicular_line() {
        let entities = vec![
            SpaceEntity::new(SpaceEntityKind::SpaceLine, 0),
            SpaceEntity::new(SpaceEntityKind::SpaceLine, 6),
        ];
        // Line 0: along X axis from (0,0,0) to (1,0,0)
        // Line 1: along Y axis from (0,0,0) to (0,1,0)
        let constraints = vec![
            SpaceConstraint::Fixed {
                point: SpacePointRef::LineStart(0),
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            SpaceConstraint::Fixed {
                point: SpacePointRef::LineEnd(0),
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
            SpaceConstraint::Fixed {
                point: SpacePointRef::LineStart(1),
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            SpaceConstraint::LinePerpendicularLine(0, 1),
        ];
        let mut params = vec![0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0];
        let fixed = vec![
            true, true, true, true, true, true, true, true, true, false, false, false,
        ];

        let result = solve_space(&mut params, &fixed, &entities, &constraints);
        assert!(result.converged, "not converged: {}", result.residual);
        // Line 1 should end up perpendicular to line 0 (along Y or Z)
        let dx2 = params[9];
        let dy2 = params[10];
        let dz2 = params[11];
        let dot = 1.0 * dx2 + 0.0 * dy2 + 0.0 * dz2;
        assert!(dot.abs() < 1e-7, "dot product should be ~0, got {dot}");
    }

    /// The 2-row constraints now report two equations; the solver must
    /// consume both rows (regression for the pre-3D-0 equation_count gap).
    #[test]
    fn parallel_direction_constraint_uses_two_rows() {
        let entities = vec![SpaceEntity::new(SpaceEntityKind::SpaceLine, 0)];
        let constraints = vec![
            SpaceConstraint::Fixed {
                point: SpacePointRef::LineStart(0),
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            SpaceConstraint::LineParallelToDir {
                line: 0,
                dx: 1.0,
                dy: 0.0,
                dz: 0.0,
            },
        ];
        assert_eq!(constraints[1].equation_count(&entities), 2);
        let mut params = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        let fixed = vec![true, true, true, false, false, false];
        let result = solve_space(&mut params, &fixed, &entities, &constraints);
        assert!(result.converged, "residual {}", result.residual);
        assert!(
            params[5].abs() < 1e-7,
            "z direction should be zero, got {}",
            params[5]
        );
    }

    #[test]
    fn planes_are_normalized_by_the_gauge_fix() {
        // The gauge fix scales the offset with the normal: (6,-3,0,2)
        // becomes ((6,-3,0)/|n|, 2/|n|).
        let mut params = vec![6.0, -3.0, 0.0, 2.0];
        let fixed = vec![false; 4];
        let entities = vec![SpaceEntity::new(SpaceEntityKind::Plane, 0)];
        normalize_planes(&mut params, &entities, &fixed);
        let len = (params[0] * params[0] + params[1] * params[1] + params[2] * params[2]).sqrt();
        assert!((len - 1.0).abs() < 1e-12, "plane normal not unit: {len}");
        assert!(
            (params[0] * (2.0 / 6.0) - params[3]).abs() < 1e-12,
            "offset not scaled with normal: n={:?} d={}",
            &params[0..3],
            params[3]
        );

        // A solve leaves the representation unit-normal (the point and the
        // plane move, but the gauge stays pinned).
        let mut params = vec![0.0, 0.0, 0.0, 6.0, -3.0, 0.0, 2.0];
        let fixed = vec![false; 7];
        let entities = vec![
            SpaceEntity::new(SpaceEntityKind::SpacePoint, 0),
            SpaceEntity::new(SpaceEntityKind::Plane, 3),
        ];
        let constraints = vec![SpaceConstraint::PointOnPlane {
            point: SpacePointRef::Point(0),
            plane: 1,
        }];
        let _ = solve_space(&mut params, &fixed, &entities, &constraints);
        let len = (params[3] * params[3] + params[4] * params[4] + params[5] * params[5]).sqrt();
        assert!(
            (len - 1.0).abs() < 1e-12,
            "plane normal not unit after solve: {len}"
        );
    }
}
