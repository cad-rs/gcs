//! Newton-Raphson GCS solver for 2D sketch constraints.
//!
//! A thin family adapter: the 2D constraint set contributes the residuals
//! and the analytic Jacobian rows (each [`Constraint`] derivative stays in
//! lockstep with its residual via the generic finite-difference CI test);
//! the decomposition and the per-component solve are the shared pipeline of
//! the crate-internal `system` module over the Newton core of [`crate::numerics`].

use crate::portable::Portable;
use std::borrow::Cow;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::sync::OnceLock;

use glam::DVec2;

use crate::constraint::{pair, Constraint};
use crate::curve::{self, Curve};
use crate::edit::ConstraintState;
use crate::entity::{carried, Entity, EntityId, EntityKind, PointRef};
use crate::expression::Expr;
use crate::limits::{self, Range};
use crate::numerics::{CoreOptions, FailurePolicy};
use crate::offset::Offset;
use crate::spline::control_points;
use crate::system::{self, Equations, SparseRow};
use crate::variables::{self, Given};

pub use crate::numerics::{
    SolveOptions, SolveResult, SolveStatus, FD_H, MAX_ITER, PIVOT_TOL, RESIDUAL_TOL,
    SOLVER_NORM_TOL,
};

/// What a constraint slot is to a solve.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Role {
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

/// The 2D constraint list as the pipeline's [`Equations`].
#[derive(Clone)]
pub(crate) struct SketchEquations<'a> {
    entities: &'a [Entity],
    constraints: &'a [Constraint],
    /// The expression of each dimension slot that has one, with what is given
    /// put in: a number, when that is all of it. None for a slot beyond the
    /// end.
    expressions: Vec<Option<Expr>>,
    /// The variables that are given a value.
    pub(crate) given: Given,
    /// The role of each constraint slot. Every evaluation of every constraint
    /// asks.
    roles: Vec<Role>,
    /// The range of each dimension slot that is to stay in one; none for a
    /// slot beyond the end of this list.
    ranges: &'a [Option<Range>],
    /// Whether the limits (see [`crate::limits`]) are in: each is then an
    /// equation while it is passed. Without them they are none at all.
    limited: bool,
    /// The [`SketchEquations::contact`] of every constraint; found the first
    /// time a tangency asks.
    contacts: OnceLock<Vec<Option<bool>>>,
    /// The contacts and the ends of arcs, which a step is not to take too far
    /// along their curve ([`curve::stride`]); found the first time a solve
    /// asks.
    strides: OnceLock<Vec<(usize, f64)>>,
    /// Every parameter that says where on a curve a point is, in order, with
    /// the point it places and whether that is an end of an arc (see
    /// [`Equations::along_curve`]); found the first time a solve asks.
    along: OnceLock<Vec<(usize, PointRef, bool)>>,
}

impl<'a> SketchEquations<'a> {
    /// Every constraint in the list is enforced.
    pub(crate) fn new(entities: &'a [Entity], constraints: &'a [Constraint]) -> Self {
        Self::with_states(entities, constraints, &[], &[], &[])
    }

    /// Only the constraints whose slot is [`ConstraintState::Active`] are
    /// enforced. A suppressed or removed one contributes no equation and
    /// keeps its index. A dimension that has a range in `ranges` is a limit
    /// rather than an equation, and one that has an expression in
    /// `expressions` has the value that comes to (see [`crate::variables`]).
    pub(crate) fn with_states(
        entities: &'a [Entity],
        constraints: &'a [Constraint],
        states: &'a [ConstraintState],
        ranges: &'a [Option<Range>],
        expressions: &[Option<Expr>],
    ) -> Self {
        let role = |(index, c): (usize, &Constraint)| {
            let is_limit = matches!(c, Constraint::BetweenEnds(_))
                || matches!(ranges.get(index), Some(Some(_)));
            match states.get(index) {
                Some(ConstraintState::Suppressed | ConstraintState::Removed) => Role::Off,
                _ if is_limit => Role::Limit,
                _ => Role::Equation,
            }
        };
        let mut eqs = Self {
            entities,
            constraints,
            expressions: Vec::new(),
            given: Given::new(),
            roles: constraints.iter().enumerate().map(role).collect(),
            ranges,
            limited: false,
            contacts: OnceLock::new(),
            strides: OnceLock::new(),
            along: OnceLock::new(),
        };
        if expressions.iter().any(Option::is_some) {
            eqs.put_in(expressions);
        }
        eqs
    }

    /// Takes the expressions, with the variables that are given put in.
    fn put_in(&mut self, expressions: &[Option<Expr>]) {
        let equation = |slot: usize| self.roles[slot] == Role::Equation;
        self.given = variables::given(self.constraints, expressions, equation);
        let worth = |v: EntityId| self.given.get(&v).map(|&(value, _)| value);
        self.expressions = (expressions.iter())
            .map(|e| e.as_ref().map(|e| e.with(&worth)))
            .collect();
        for (role, e) in self.roles.iter_mut().zip(&self.expressions) {
            *role = match (*role, e) {
                (Role::Equation, Some(Expr::Number(_))) => Role::Given,
                (Role::Equation, Some(_)) => Role::Open,
                (role, _) => role,
            };
        }
    }

    /// The same with the limits in.
    pub(crate) fn with_limits(mut self) -> Self {
        self.limited = true;
        self
    }

    fn range(&self, index: usize) -> Option<&Range> {
        self.ranges.get(index)?.as_ref()
    }

    /// The limits, kept or not, that are to be.
    pub(crate) fn limits(&self) -> impl Iterator<Item = usize> + '_ {
        let roles = self.roles.iter().enumerate();
        roles
            .filter(|(_, role)| **role == Role::Limit)
            .map(|(i, _)| i)
    }

    /// The equation that holds limit `index` to the end it has passed, if it
    /// has.
    pub(crate) fn held(&self, index: usize, params: &[f64]) -> Option<Constraint> {
        let range = self.range(index);
        limits::passed(&self.constraints[index], range, params, self.entities)
    }

    /// How far limit `index` is passed.
    pub(crate) fn passed_by(&self, index: usize, params: &[f64]) -> f64 {
        let range = self.range(index);
        limits::residual(&self.constraints[index], range, params, self.entities)
    }

    fn is_active(&self, index: usize) -> bool {
        match self.roles[index] {
            Role::Off => false,
            Role::Equation | Role::Given | Role::Open => true,
            Role::Limit => self.limited,
        }
    }

    /// The expression of constraint `index`, with what is given put in.
    fn expression(&self, index: usize) -> Option<&Expr> {
        self.expressions.get(index)?.as_ref()
    }

    /// The value of dimension `index`, with the variables that are not given
    /// as they are in `params`.
    pub(crate) fn value(&self, index: usize, params: &[f64]) -> Option<f64> {
        match self.expression(index) {
            Some(e) => Some(e.value(&|v| variables::stored(v, params, self.entities))),
            None => self.constraints[index].value(),
        }
    }

    /// The derivative of the residual of equation `row` of constraint `index`
    /// over its value, when it is one that has a value.
    pub(crate) fn driven_slope(&self, index: usize, row: usize, params: &[f64]) -> Option<f64> {
        let c = self.at(index, params);
        (!matches!(self.roles[index], Role::Off | Role::Limit) && c.value().is_some())
            .then(|| c.value_slope(row, params, self.entities))
    }

    /// The parameters of the unknown variables in the constraints `group`,
    /// and what each costs to move ([`variables::cost`]).
    pub(crate) fn variable_costs(
        &self,
        group: impl Iterator<Item = usize>,
        params: &[f64],
    ) -> BTreeMap<usize, f64> {
        let mut slopes = BTreeMap::new();
        for index in group {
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

    /// The derivatives of the equations of constraint `index` over the unknown
    /// variables its value depends on: of which equation, over which
    /// parameter.
    fn by_variables(&self, index: usize, params: &[f64], out: &mut dyn FnMut(usize, usize, f64)) {
        let Some(e) = self.expression(index) else {
            return;
        };
        let c = self.at(index, params);
        let of = |v: EntityId| variables::stored(v, params, self.entities);
        for row in 0..c.equation_count(self.entities) {
            let slope = c.value_slope(row, params, self.entities);
            e.gradient(&of, slope, &mut |v, by| {
                out(row, self.entities[v].param(0), by)
            });
        }
    }

    /// Constraint `index` with its value at `params` (see
    /// [`SketchEquations::value`]).
    fn at(&self, index: usize, params: &[f64]) -> Cow<'_, Constraint> {
        let mut c = Cow::Borrowed(&self.constraints[index]);
        if self.expression(index).is_some() {
            let value = self.value(index, params);
            c.to_mut().set_value(value.unwrap_or(f64::NAN));
        }
        c
    }

    /// The entities constraint `index` acts on: those it refers to, the
    /// curve of every contact among them, and the unknown variables its
    /// value depends on.
    pub(crate) fn acts_on(&self, index: usize) -> impl Iterator<Item = EntityId> + '_ {
        self.constraints[index]
            .entities()
            .flat_map(|e| carried(e, self.entities))
            .chain(self.expression(index).map_or(Vec::new(), Expr::variables))
    }

    /// The end of its line at which tangency `index` touches its circle, when
    /// another active constraint puts that end there: whether it is the
    /// line's end rather than its start.
    ///
    /// That is the profile a sketcher draws a line tangent to an arc with: the
    /// line starts where the arc ends, and the two are tangent there. At the
    /// solution the tangency is then a double root of its own equation — the
    /// distance from the centre to the line, less the radius, changes only at
    /// second order as the line turns about a point on the circle — so Newton
    /// converges linearly to it, the position is determined to about the
    /// square root of the tolerance, and the diagnosis reads the configuration
    /// as singular or not depending on how close the solve came. With the
    /// contact point known, the same tangency is a simple root of another
    /// equation: the line runs along the circle's tangent at that point (see
    /// [`tangent_at`]).
    pub(crate) fn contact(&self, index: usize) -> Option<bool> {
        match self.constraints[index] {
            Constraint::Tangent { .. } => {
                self.contacts.get_or_init(|| self.contacts_of_all())[index]
            }
            _ => None,
        }
    }

    /// [`SketchEquations::contact`] of every constraint. What puts a line's
    /// end on a circle is `PointOnCircle`, or being an endpoint of it when it is
    /// an arc, or a contact on it; of the end of the line itself, or of a point
    /// the coincidences make one with it.
    fn contacts_of_all(&self) -> Vec<Option<bool>> {
        let line_end = |p: PointRef| match p {
            PointRef::LineStart(line) => Some((line, false)),
            PointRef::LineEnd(line) => Some((line, true)),
            _ => None,
        };
        let of_circle = |p: PointRef| match p {
            PointRef::ArcStart(arc) | PointRef::ArcEnd(arc) => Some(arc),
            PointRef::OnCurve(contact) => self.entities[contact].on,
            _ => None,
        };
        let active = || (0..self.constraints.len()).filter(|&i| self.is_active(i));
        // The points the coincidences make one, as classes.
        let mut class: HashMap<PointRef, usize> = HashMap::new();
        let mut parent: Vec<usize> = Vec::new();
        let mut id = |p: PointRef, parent: &mut Vec<usize>| {
            *class.entry(p).or_insert_with(|| {
                parent.push(parent.len());
                parent.len() - 1
            })
        };
        fn root(parent: &mut [usize], mut i: usize) -> usize {
            while parent[i] != i {
                parent[i] = parent[parent[i]];
                i = parent[i];
            }
            i
        }
        let mut circles_of: Vec<(PointRef, EntityId)> = Vec::new();
        for i in active() {
            match self.constraints[i] {
                Constraint::Coincident(a, b) => {
                    let (a, b) = (id(a, &mut parent), id(b, &mut parent));
                    let (a, b) = (root(&mut parent, a), root(&mut parent, b));
                    parent[a] = b;
                }
                Constraint::PointOnCircle { point, circle } => {
                    id(point, &mut parent);
                    circles_of.push((point, circle));
                }
                _ => {}
            }
        }
        // (circle, line, whether it is the line's end).
        let mut on_circle: HashSet<(EntityId, EntityId, bool)> = HashSet::new();
        let points: Vec<(PointRef, usize)> = class.iter().map(|(&p, &k)| (p, k)).collect();
        circles_of.extend(points.iter().filter_map(|&(p, _)| Some((p, of_circle(p)?))));
        let mut by_class: HashMap<usize, Vec<EntityId>> = HashMap::new();
        for (p, circle) in circles_of {
            let k = root(&mut parent, class[&p]);
            by_class.entry(k).or_default().push(circle);
        }
        for &(p, k) in &points {
            let (Some((line, at_end)), Some(circles)) =
                (line_end(p), by_class.get(&root(&mut parent, k)))
            else {
                continue;
            };
            on_circle.extend(circles.iter().map(|&circle| (circle, line, at_end)));
        }
        let mut contacts = vec![None; self.constraints.len()];
        for i in active() {
            if let Constraint::Tangent { circle, line } = self.constraints[i] {
                contacts[i] = [false, true]
                    .into_iter()
                    .find(|&at_end| on_circle.contains(&(circle, line, at_end)));
            }
        }
        contacts
    }

    /// Tangency `index` as an equation at the point where it touches
    /// ([`tangent_at`]), when that is known ([`SketchEquations::contact`]).
    fn at_contact(&self, index: usize, params: &[f64]) -> Option<(f64, [(usize, f64); 6])> {
        let Constraint::Tangent { circle, line } = self.constraints[index] else {
            return None;
        };
        let at_end = self.contact(index)?;
        Some(tangent_at(
            params,
            &self.entities[line],
            &self.entities[circle],
            at_end,
        ))
    }
}

/// The tangency of `line` to `circle` at a point `at` of it, its end
/// (`at_end`) or its start, as an equation that is regular at its root:
/// `ρ·θ`, where `ρ` is the distance from the centre to `at` and `θ` the
/// angle from the tangent the circle has there to the line, taken modulo a
/// half turn, in (−π/2, π/2]: the line along the tangent either way is a
/// root, as the distance equation of [`Constraint::Tangent`] has the circle
/// on either side of the line (its residual is `|(C − P) × d| / |d| − r`).
/// Which side it is on is held by the branch witness. The radius does not
/// enter: the constraint that put `at` on the circle holds it to the radius.
///
/// Turning the line about `at` changes the residual by `ρ` per radian,
/// where the distance equation changed by nothing at first order.
/// Returns the residual and its Jacobian row.
fn tangent_at(
    params: &[f64],
    line: &Entity,
    circle: &Entity,
    at_end: bool,
) -> (f64, [(usize, f64); 6]) {
    let (start, end) = (pair(params, line, 0), pair(params, line, 2));
    let d = end - start;
    let w = pair(params, circle, 0) - if at_end { end } else { start };
    let rho = w.length().max(SOLVER_NORM_TOL);
    let d_sq = d.length_squared().max(SOLVER_NORM_TOL * SOLVER_NORM_TOL);
    // A tangent: w turned a quarter turn counter-clockwise, which makes
    // `w × d = +ρ·|d|` along it; the line reversed is as much a root.
    let t = w.perp();
    let turn = t.perp_dot(d).arc_tangent2(t.dot(d));
    let theta = if turn > std::f64::consts::FRAC_PI_2 {
        turn - std::f64::consts::PI
    } else if turn <= -std::f64::consts::FRAC_PI_2 {
        turn + std::f64::consts::PI
    } else {
        turn
    };
    let residual = rho * theta;
    // θ = φ(d) − φ(w) − π/2: ∂φ(d)/∂d = d⊥/|d|², ∂φ(w)/∂w = w⊥/|w|². A line
    // of no length has no direction: θ reads as nothing, and still, as the
    // relations of such a line do everywhere (see `line_direction`).
    let by_d = d.perp() * (rho / d_sq);
    let by_w = if d == DVec2::ZERO {
        DVec2::ZERO
    } else {
        w * (theta / rho) - w.perp() / rho
    };
    // d = end − start, w = centre − at.
    let (mut by_start, mut by_end) = (-by_d, by_d);
    if at_end {
        by_end -= by_w;
    } else {
        by_start -= by_w;
    }
    let row = [
        (line.param(0), by_start.x),
        (line.param(1), by_start.y),
        (line.param(2), by_end.x),
        (line.param(3), by_end.y),
        (circle.param(0), by_w.x),
        (circle.param(1), by_w.y),
    ];
    (residual, row)
}

impl Equations for SketchEquations<'_> {
    fn constraint_count(&self) -> usize {
        self.constraints.len()
    }

    fn equation_count(&self, index: usize) -> usize {
        if self.is_active(index) {
            self.constraints[index].equation_count(self.entities)
        } else {
            0
        }
    }

    fn closed_form(
        &self,
        sub: &[usize],
        keep: &[bool],
        members: [&[usize]; 2],
        params: &[f64],
    ) -> Option<(Vec<[f64; 2]>, [usize; 2])> {
        let free = crate::closed_form::Free(members);
        let mut loci = Vec::new();
        let mut kept_rows = Vec::new();
        let mut row = 0;
        let mut point = None;
        for &c in sub {
            let count = self.equation_count(c);
            let rows: Vec<usize> = (0..count)
                .filter(|k| keep.get(row + k) == Some(&true))
                .collect();
            row += count;
            if rows.is_empty() {
                continue;
            }
            // Of the plain equations only: not a limit, not an open
            // expression, not a contact worked out as it is held.
            match self.roles[c] {
                Role::Equation if self.at_contact(c, params).is_none() => {}
                Role::Given => {}
                _ => return None,
            }
            let constraint = self.at(c, params);
            let these = crate::closed_form::free_parameters(&constraint, free, self.entities)?;
            if point.is_some_and(|p| p != these) {
                return None;
            }
            point = Some(these);
            for k in rows {
                loci.push(crate::closed_form::locus(
                    &constraint,
                    k,
                    free,
                    params,
                    self.entities,
                )?);
                kept_rows.push((c, k));
            }
        }
        let ([a, b], Some(([pa, pb], x_first))) = (<[_; 2]>::try_from(loci).ok()?, point) else {
            return None;
        };
        let points = crate::closed_form::meet(a, b)?;
        // Each as the values of the two parameters, kept where both equations
        // hold.
        let mut trial = params.to_vec();
        let mut out = Vec::new();
        let mut residual = Vec::new();
        for at in points {
            let values = if x_first { [at.x, at.y] } else { [at.y, at.x] };
            (trial[pa], trial[pb]) = (values[0], values[1]);
            let size = at.length().max(1.0);
            let holds = kept_rows.iter().all(|&(c, k)| {
                residual.clear();
                residual.resize(self.equation_count(c), 0.0);
                self.residuals(c, &trial, &mut residual);
                residual[k].abs() <= 1.0e-9 * size
            });
            if holds && values.iter().all(|v| v.is_finite()) {
                out.push(values);
            }
        }
        Some((out, [pa, pb]))
    }

    fn residuals(&self, index: usize, params: &[f64], out: &mut [f64]) {
        if !self.is_active(index) {
            return;
        }
        match self.roles[index] {
            Role::Limit => out[0] = self.passed_by(index, params),
            Role::Given | Role::Open => {
                self.at(index, params).residuals(params, self.entities, out);
            }
            _ => match self.at_contact(index, params) {
                Some((residual, _)) => out[0] = residual,
                None => self.constraints[index].residuals(params, self.entities, out),
            },
        }
    }

    fn branch_witnesses(&self, index: usize, params: &[f64], out: &mut Vec<f64>) {
        if !self.is_active(index) {
            return;
        }
        // Every quantity below is a ratio of two lengths of the same
        // geometry, so it reads the same at any scale; a degenerate piece
        // (a line of no length, a circle of no radius) gives zero, which
        // is "no side" and holds nothing.
        let pair = |id: EntityId, k: usize| pair(params, &self.entities[id], k);
        let direction = |line: EntityId| (pair(line, 2) - pair(line, 0)).normalize_or_zero();
        let length = |line: EntityId| (pair(line, 2) - pair(line, 0)).length();
        let tangent = |point: PointRef| {
            curve::jet_at(point, params, self.entities)
                .d1
                .normalize_or_zero()
        };
        let at = |point: PointRef| DVec2::from(point.point_coords(params, self.entities));
        let radius = |circle: EntityId| params[self.entities[circle].param(2)];
        // The cosine of how far the angle from `a` to `b` is from `angle`.
        let along = |angle: f64, a: DVec2, b: DVec2| {
            angle.cosine() * a.dot(b) + angle.sine() * a.perp_dot(b)
        };
        let over = |value: f64, scale: f64| {
            if scale > 0.0 {
                value / scale
            } else {
                0.0
            }
        };
        // The sign of a radius. Where a radius is added to a distance, or
        // taken from one, the equation holds on through a radius of nothing:
        // the circle comes out with a negative one, on the other side of
        // what it touches. `size` is a length beside it, next to which a
        // circle that has shrunk to a point has no sign but a rounding's.
        let way_round =
            |circle: EntityId, size: f64| over(radius(circle), radius(circle).abs() + size);

        match *self.at(index, params) {
            // Which side of the line the circle sits on, and which way
            // round the circle is.
            Constraint::Tangent { circle, line } => {
                let off = direction(line).perp_dot(pair(circle, 0) - pair(line, 0));
                out.push(over(off, length(line)));
                out.push(way_round(circle, length(line)));
            }
            Constraint::CircleLineDistance { circle, line, .. } => {
                out.push(way_round(circle, length(line)));
            }
            Constraint::PointCircleDistance { point, circle, .. } => {
                let away = (at(point) - pair(circle, 0)).length();
                out.push(way_round(circle, away));
            }
            Constraint::CircleCircleTangent { c1, c2, external }
            | Constraint::CircleCircleDistance {
                c1, c2, external, ..
            }
            | Constraint::ArcArcTangent {
                a1: c1,
                a2: c2,
                external,
            } => {
                out.push(way_round(c1, radius(c2).abs()));
                out.push(way_round(c2, radius(c1).abs()));
                // On the inside the smaller circle is in the larger one;
                // which is which can turn over, and the residual
                // `|r1 − r2|` holds either way.
                if !external {
                    let both = radius(c1).abs() + radius(c2).abs();
                    out.push(over(radius(c1) - radius(c2), both));
                }
            }
            // Whether the second line runs along the angle or against it:
            // the residual `sin(angle − θ)` holds at `θ` and at `θ + π`
            // alike, and `cos(angle − θ)` is +1 at the one and −1 at the
            // other. It is read against the value the geometry was solved
            // for (see `Sketch::branch_signature`), so a dimension that
            // takes the angle round a half turn is no turn-over, and one
            // that lands on the reversed line is — which side the angle
            // opens to (`sin θ`) told neither: measured, 74 of 180 edits
            // between ten angles came out reversed with nothing said, and
            // 6 that crossed a half turn stalled.
            Constraint::Angle { l1, l2, angle_rad } => {
                out.push(along(angle_rad, direction(l1), direction(l2)));
            }
            // The same, the directions from the vertex.
            Constraint::PointAngle {
                a,
                vertex,
                b,
                angle_rad,
            } => {
                let v = at(vertex);
                let unit = |p: PointRef| (at(p) - v).normalize_or_zero();
                out.push(along(angle_rad, unit(a), unit(b)));
            }
            Constraint::LineAngle { line, angle_rad } => {
                out.push(DVec2::from_angle(angle_rad).dot(direction(line)));
            }
            Constraint::EqualAngle { l1, l2, l3, l4 } => {
                let (a, b) = (direction(l1), direction(l2));
                let (c, d) = (direction(l3), direction(l4));
                out.push(a.dot(b) * c.dot(d) + a.perp_dot(b) * c.perp_dot(d));
            }
            Constraint::Offset {
                of, is, opposite, ..
            } => Offset::new(of, is, opposite, self.entities).witnesses(params, out),
            // Parallel: the same way round or opposite. Perpendicular:
            // which of the two quarter turns.
            Constraint::Parallel(a, b) | Constraint::Collinear(a, b) => {
                out.push(direction(a).dot(direction(b)));
            }
            Constraint::Perpendicular(a, b) => out.push(direction(a).perp_dot(direction(b))),
            // The same three between the tangents of two curves at a point.
            Constraint::TangentAt { a, b } => out.push(tangent(a).dot(tangent(b))),
            Constraint::NormalAt { a, b } => out.push(tangent(a).perp_dot(tangent(b))),
            Constraint::AngleAt { a, b, angle_rad } => {
                out.push(along(angle_rad, tangent(a), tangent(b)));
            }
            // Which way round the line runs: a horizontal line is
            // horizontal pointing either way, and a rectangle held by
            // horizontal and vertical sides has a mirrored twin on the
            // far side of zero width.
            Constraint::Horizontal(line) => out.push(direction(line).x),
            Constraint::Vertical(line) => out.push(direction(line).y),
            // Which side of the mirror the first point is on.
            Constraint::Symmetric { p1, p2, line } => {
                let (p1, p2) = (at(p1), at(p2));
                out.push(over(
                    direction(line).perp_dot(p1 - pair(line, 0)),
                    0.5 * (p1 - p2).length(),
                ));
            }
            // The rest hold on one connected set of configurations:
            // distances, lengths, radii, coincidences, points on lines
            // and circles, equal lengths and radii, midpoints, concentric
            // centres, a point symmetric about another. (An arc's sweep
            // direction is a property of the entity rather than of a
            // constraint, and no 2D constraint holds it; it is not watched.)
            _ => {}
        }
    }

    fn jacobian(&self, index: usize, params: &[f64], out: &mut [SparseRow]) {
        if !self.is_active(index) {
            return;
        }
        match self.roles[index] {
            Role::Limit => {
                let (c, range) = (&self.constraints[index], self.range(index));
                out[0].extend(limits::jacobian(c, range, params, self.entities));
            }
            Role::Given | Role::Open => {
                self.at(index, params).jacobian(params, self.entities, out);
                self.by_variables(index, params, &mut |row, param, by| {
                    out[row].push((param, by));
                });
            }
            _ => match self.at_contact(index, params) {
                Some((_, row)) => out[0].extend(row),
                None => self.constraints[index].jacobian(params, self.entities, out),
            },
        }
    }

    fn step_limits(&self) -> &[(usize, f64)] {
        self.strides.get_or_init(|| {
            let mut limits: Vec<(usize, f64)> = Vec::new();
            for (id, e) in self.entities.iter().enumerate() {
                let curve = e.on.filter(|_| e.kind == EntityKind::Contact);
                let stride = curve::stride(Curve::new(curve.unwrap_or(id), self.entities));
                let places = match (e.kind, e.kind.ends()) {
                    (EntityKind::Contact, _) => 0..1,
                    (_, Some(start)) => start..start + 2,
                    _ => 0..0,
                };
                if stride.is_finite() {
                    limits.extend(places.map(|k| (e.param(k), stride)));
                }
            }
            limits.sort_unstable_by_key(|&(param, _)| param);
            limits
        })
    }

    /// The ends of an arc of a circle, an ellipse, a hyperbola or a parabola
    /// (with how fast they move along it), or of an offset, on it, and a
    /// contact's place on what it touches.
    fn along_curve(&self, param: usize, params: &[f64]) -> Option<system::Along> {
        let along = self.along.get_or_init(|| {
            let mut along: Vec<(usize, PointRef, bool)> = Vec::new();
            for (id, e) in self.entities.iter().enumerate() {
                match (e.kind, e.kind.ends()) {
                    (EntityKind::Contact, _) => {
                        along.push((e.param(0), PointRef::OnCurve(id), false));
                    }
                    (kind, Some(start)) => {
                        let arc = kind != EntityKind::Offset;
                        along.extend([
                            (e.param(start), PointRef::ArcStart(id), arc),
                            (e.param(start + 1), PointRef::ArcEnd(id), arc),
                        ]);
                    }
                    _ => {}
                }
            }
            along.sort_unstable_by_key(|&(param, ..)| param);
            along
        });
        let at = along.binary_search_by_key(&param, |&(p, ..)| p).ok()?;
        let (_, place, arc) = along[at];
        Some(if arc {
            let speed = curve::jet_at(place, params, self.entities).d1.length();
            system::Along::ArcEnd(speed)
        } else {
            system::Along::Place
        })
    }

    fn step_scales(&self, group: &[usize], columns: &[usize], params: &[f64]) -> Option<Vec<f64>> {
        if self.expressions.is_empty() {
            return None;
        }
        let costs = self.variable_costs(group.iter().copied(), params);
        let scale = |column| costs.get(column).map_or(1.0, |cost| 1.0 / cost);
        (!costs.is_empty()).then(|| columns.iter().map(scale).collect())
    }

    fn alias(&self, index: usize, row: usize) -> Option<system::Alias> {
        match self.roles[index] {
            Role::Equation => self.constraints[index].alias(row, self.entities),
            Role::Given => self.at(index, &[]).alias(row, self.entities),
            _ => None,
        }
    }

    /// Every 2D equation is a length (the angular relations are scaled by
    /// the lengths of their lines). The size of a component is the larger
    /// side of the box around the entities its active constraints act on,
    /// circles and arcs taken whole, an ellipse as the circle around it.
    fn length_scale(&self, group: &[usize], params: &[f64], enough: f64) -> Option<f64> {
        let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        let mut add = |x: f64, y: f64, r: f64| {
            lo[0] = lo[0].min(x - r);
            lo[1] = lo[1].min(y - r);
            hi[0] = hi[0].max(x + r);
            hi[1] = hi[1].max(y + r);
            (hi[0] - lo[0]).max(hi[1] - lo[1])
        };
        let mut size = f64::NEG_INFINITY;
        for &index in group {
            if !self.is_active(index) {
                continue;
            }
            for id in self.acts_on(index) {
                let e = &self.entities[id];
                let p = |k: usize| params[e.param(k)];
                size = match e.kind {
                    EntityKind::Point => add(p(0), p(1), 0.0),
                    EntityKind::Line => {
                        add(p(0), p(1), 0.0);
                        add(p(2), p(3), 0.0)
                    }
                    EntityKind::Circle | EntityKind::Arc => add(p(0), p(1), p(2).abs()),
                    EntityKind::Ellipse | EntityKind::EllipseArc => {
                        let major = (p(2) - p(0)).hypotenuse(p(3) - p(1));
                        add(p(0), p(1), major.max(p(4).abs()))
                    }
                    // As far as its ends, and its vertex and focus.
                    EntityKind::HyperbolaArc | EntityKind::ParabolaArc => {
                        for end in [PointRef::ArcStart(id), PointRef::ArcEnd(id)] {
                            let (x, y) = end.point_coords(params, self.entities);
                            add(x, y, 0.0);
                        }
                        add(p(0), p(1), 0.0);
                        add(p(2), p(3), 0.0)
                    }
                    EntityKind::Spline => {
                        let controls = control_points(&params[e.params()]);
                        controls.fold(size, |_, c| add(c.x, c.y, 0.0))
                    }
                    EntityKind::Contact => {
                        let (x, y) = PointRef::OnCurve(id).point_coords(params, self.entities);
                        add(x, y, 0.0)
                    }
                    // (The curve it is of is there as well.) The host's curve
                    // is where it is: what is on it measures it.
                    EntityKind::Offset | EntityKind::Variable | EntityKind::HostCurve => size,
                };
            }
            if size >= enough {
                break;
            }
        }
        size.is_finite().then_some(size)
    }
}

/// Solves the components `plans` of `eqs`. Where one has unknown variables
/// they start from what the geometry has (see [`crate::variables`]), and go
/// back to what they were with it if that solve fails.
fn solve_settled(
    eqs: &SketchEquations,
    params: &mut [f64],
    fixed: &[bool],
    plans: &system::Plans,
    only: Option<&[usize]>,
    options: &CoreOptions,
) -> SolveResult {
    let is_open = |ordinal: &usize| {
        let mut slots = plans.components()[*ordinal].iter();
        slots.any(|&c| eqs.roles[c] == Role::Open)
    };
    let selected = || (0..plans.components().len()).filter(|o| only.is_none_or(|s| s.contains(o)));
    let open: Vec<usize> = if eqs.expressions.is_empty() {
        Vec::new()
    } else {
        selected().filter(is_open).collect()
    };
    if open.is_empty() {
        return system::solve_planned(eqs, params, fixed, plans, only, options);
    }
    let rest: Vec<usize> = selected().filter(|o| !open.contains(o)).collect();
    let mut result = system::solve_planned(eqs, params, fixed, plans, Some(&rest), options);
    for ordinal in open {
        let slots = plans.components()[ordinal].iter();
        let dimensions: Vec<(&Constraint, &Expr)> = slots
            .filter(|&&c| eqs.roles[c] == Role::Open)
            .filter_map(|&c| Some((&eqs.constraints[c], eqs.expression(c)?)))
            .collect();
        let were = variables::settle(&dimensions, params, fixed, eqs.entities, options);
        let one = system::solve_planned(eqs, params, fixed, plans, Some(&[ordinal]), options);
        if !one.converged && options.on_failure == FailurePolicy::Restore {
            were.iter().for_each(|&(p, was)| params[p] = was);
        }
        result.absorb(&one);
    }
    result.residual = system::residual_rms(eqs, params);
    result
}

/// Solves the components `plans` of `eqs`, in which the limits are not, and
/// goes on from there with the limits in where one has been passed (see
/// [`crate::limits`]); if that fails, once more from the start, which solves
/// another third of what is left. Of a localized solve (`only`) the limits
/// that count are those on what it solves.
pub(crate) fn solve_within(
    eqs: &SketchEquations,
    params: &mut [f64],
    fixed: &[bool],
    plans: &system::Plans,
    only: Option<&[usize]>,
    options: &CoreOptions,
) -> SolveResult {
    if eqs.limits().next().is_none() {
        return solve_settled(eqs, params, fixed, plans, only, options);
    }
    let start = params.to_vec();
    let mut result = solve_settled(eqs, params, fixed, plans, only, options);
    let limited = eqs.clone().with_limits();
    let solved = only.map(|only| system::touched_params(eqs, &plans.merged(only), params));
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
    let plans = system::Plans::new(&limited, params);
    for (ordinal, group) in plans.components().iter().enumerate() {
        if !group.iter().any(|c| passed.contains(c)) {
            continue;
        }
        let solve = |params: &mut [f64]| {
            solve_settled(&limited, params, fixed, &plans, Some(&[ordinal]), options)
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

/// Run the Newton-Raphson solver over every connected component of the
/// constraint graph (solver roadmap M3: full solve = per-component solve,
/// which is what makes incremental re-solve result-identical by
/// construction).
///
/// - `params`: full parameter vector (modified in-place for free params).
/// - `fixed`: mask — `fixed[i] == true` means `params[i]` is held constant.
/// - `entities`: entity metadata (for constraint evaluation).
/// - `constraints`: list of constraints.
///
/// Uses the default [`SolveOptions`]: a component that does not converge
/// gets its starting parameters back (see
/// [`FailurePolicy`]).
pub fn solve(
    params: &mut [f64],
    fixed: &[bool],
    entities: &[Entity],
    constraints: &[Constraint],
) -> SolveResult {
    solve_with(
        params,
        fixed,
        entities,
        constraints,
        &SolveOptions::default(),
    )
}

/// [`solve`] with explicit [`SolveOptions`].
pub fn solve_with(
    params: &mut [f64],
    fixed: &[bool],
    entities: &[Entity],
    constraints: &[Constraint],
    options: &SolveOptions,
) -> SolveResult {
    let components = crate::graph::constraint_components(params, entities, constraints);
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
/// entry point behind the sketcher's incremental rebuild (M3.2).
pub fn solve_components(
    params: &mut [f64],
    fixed: &[bool],
    entities: &[Entity],
    constraints: &[Constraint],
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
    entities: &[Entity],
    constraints: &[Constraint],
    components: &[Vec<usize>],
    only: Option<&[usize]>,
    options: &SolveOptions,
) -> SolveResult {
    let eqs = SketchEquations::new(entities, constraints).with_limits();
    system::solve_components(
        &eqs,
        params,
        fixed,
        system::Parts::Given(components),
        only,
        &CoreOptions::from(options),
        |_, _| {},
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_point_goes_where_it_is_fixed() {
        use crate::constraint::Constraint;
        use crate::entity::{Entity, EntityKind, PointRef};

        let entities = vec![Entity::new(EntityKind::Point, 0)];
        let constraints = vec![Constraint::Fixed {
            point: PointRef::Point(0),
            x: 0.0,
            y: 0.0,
        }];
        let mut params = vec![3.0_f64, 7.0];
        let fixed = vec![false, false];

        let result = solve(&mut params, &fixed, &entities, &constraints);
        assert!(result.converged, "not converged: {}", result.residual);
        assert!((params[0] - 0.0).abs() < 1e-7);
        assert!((params[1] - 0.0).abs() < 1e-7);
    }

    // ─── Constraint solver edge case tests ───────────────────────────────────

    #[test]
    fn under_constrained_system_converges() {
        // One point with only Fixed X — under-constrained (Y is free).
        // The solver should still converge (it takes the minimum-norm step).
        use crate::constraint::Constraint;
        use crate::entity::{Entity, EntityKind, PointRef};

        let entities = vec![Entity::new(EntityKind::Point, 0)];
        let constraints = vec![Constraint::Fixed {
            point: PointRef::Point(0),
            x: 5.0,
            y: 0.0,
        }];
        let mut params = vec![0.0, 3.0]; // x=0 (wrong), y=3 (free)
        let fixed = vec![false, false];

        let result = solve(&mut params, &fixed, &entities, &constraints);
        assert!(
            result.converged,
            "under-constrained should converge: residual={}",
            result.residual
        );
        assert!(
            (params[0] - 5.0).abs() < 1e-7,
            "x should be 5.0, got {}",
            params[0]
        );
    }

    #[test]
    fn over_constrained_consistent_system() {
        // A point fixed at (3,4) by two Fixed constraints (redundant but consistent).
        use crate::constraint::Constraint;
        use crate::entity::{Entity, EntityKind, PointRef};

        let entities = vec![Entity::new(EntityKind::Point, 0)];
        let constraints = vec![
            Constraint::Fixed {
                point: PointRef::Point(0),
                x: 3.0,
                y: 4.0,
            },
            Constraint::Fixed {
                point: PointRef::Point(0),
                x: 3.0,
                y: 4.0,
            }, // duplicate
        ];
        let mut params = vec![0.0, 0.0];
        let fixed = vec![false, false];

        let result = solve(&mut params, &fixed, &entities, &constraints);
        assert!(
            result.converged,
            "over-constrained consistent should converge: residual={}, iterations={}",
            result.residual, result.iterations
        );
        assert!(
            (params[0] - 3.0).abs() < 1e-6,
            "x should be 3.0, got {}",
            params[0]
        );
        assert!(
            (params[1] - 4.0).abs() < 1e-6,
            "y should be 4.0, got {}",
            params[1]
        );
    }

    #[test]
    fn over_constrained_inconsistent_system() {
        // Two points with conflicting constraints:
        // p0 fixed at (0,0), p1 fixed at (1,1), but PointDistance=5 (impossible, max dist=sqrt(2)).
        use crate::constraint::Constraint;
        use crate::entity::{Entity, EntityKind, PointRef};

        let entities = vec![
            Entity::new(EntityKind::Point, 0),
            Entity::new(EntityKind::Point, 1),
        ];
        let constraints = vec![
            Constraint::Fixed {
                point: PointRef::Point(0),
                x: 0.0,
                y: 0.0,
            },
            Constraint::Fixed {
                point: PointRef::Point(1),
                x: 1.0,
                y: 1.0,
            },
            Constraint::PointDistance {
                p1: PointRef::Point(0),
                p2: PointRef::Point(1),
                distance: 5.0,
            },
        ];
        let mut params = vec![0.0, 0.0, 1.0, 1.0];
        let fixed = vec![false, false, false, false];

        let result = solve(&mut params, &fixed, &entities, &constraints);
        // This system is inconsistent — it may not fully converge but should not panic.
        // The solver should report non-convergence.
        assert!(!result.converged, "inconsistent system should not converge");
    }

    #[test]
    fn grid_system_converges() {
        // A 4x4 grid of points with distance constraints in both directions:
        // 32 parameters, 24 distance rows plus three anchored points.
        //
        // This test used to be `large_system_makes_progress` and only asked
        // for a residual below 0.5. It never converged because the entities
        // were laid out with `param_start = i` instead of `2 * i`, so
        // neighbouring points shared a coordinate and the system was
        // inconsistent. With the layout fixed it converges outright.
        use crate::constraint::Constraint;
        use crate::entity::{Entity, EntityKind, PointRef};

        let n = 4; // 4x4 grid = 16 points
        let spacing = 1.0;
        let n_points = n * n;

        let entities: Vec<Entity> = (0..n_points)
            .map(|i| Entity::new(EntityKind::Point, 2 * i))
            .collect();

        let mut constraints = Vec::new();

        // Horizontal distance constraints
        for r in 0..n {
            for c in 0..n - 1 {
                let i = r * n + c;
                let j = r * n + c + 1;
                constraints.push(Constraint::PointDistance {
                    p1: PointRef::Point(i),
                    p2: PointRef::Point(j),
                    distance: spacing,
                });
            }
        }

        // Vertical distance constraints
        for r in 0..n - 1 {
            for c in 0..n {
                let i = r * n + c;
                let j = (r + 1) * n + c;
                constraints.push(Constraint::PointDistance {
                    p1: PointRef::Point(i),
                    p2: PointRef::Point(j),
                    distance: spacing,
                });
            }
        }

        // Fix corner point at origin (removes translation DOF)
        constraints.push(Constraint::Fixed {
            point: PointRef::Point(0),
            x: 0.0,
            y: 0.0,
        });

        // Fix point (0,1) on Y axis (removes rotation DOF)
        constraints.push(Constraint::Fixed {
            point: PointRef::Point(n),
            x: 0.0,
            y: spacing,
        });

        // Fix point (1,0) on X axis (removes reflection DOF)
        constraints.push(Constraint::Fixed {
            point: PointRef::Point(1),
            x: spacing,
            y: 0.0,
        });

        // Initialize params: place all points on a regular grid with perturbation
        let mut params: Vec<f64> = vec![0.0; n_points * 2];
        for r in 0..n {
            for c in 0..n {
                let i = r * n + c;
                params[2 * i] = c as f64 * spacing + 0.01;
                params[2 * i + 1] = r as f64 * spacing + 0.01;
            }
        }

        let fixed = vec![false; n_points * 2];

        let result = solve(&mut params, &fixed, &entities, &constraints);
        assert!(
            result.converged,
            "grid should converge: status={:?}, residual={}, iterations={}",
            result.status, result.residual, result.iterations
        );
        assert_eq!(result.status, SolveStatus::Converged);
        // The three anchors landed where they were pinned.
        for (point, x, y) in [(0, 0.0, 0.0), (n, 0.0, spacing), (1, spacing, 0.0)] {
            assert!((params[2 * point] - x).abs() < 1e-7, "point {point} x");
            assert!((params[2 * point + 1] - y).abs() < 1e-7, "point {point} y");
        }
    }

    #[test]
    fn empty_constraints_converge_immediately() {
        use crate::entity::{Entity, EntityKind};

        let entities = vec![Entity::new(EntityKind::Point, 0)];
        let constraints: Vec<Constraint> = vec![];
        let mut params = vec![42.0, 99.0];
        let fixed = vec![false, false];

        let result = solve(&mut params, &fixed, &entities, &constraints);
        assert!(
            result.converged,
            "empty constraints should trivially converge"
        );
        assert_eq!(result.residual, 0.0);
        assert_eq!(result.iterations, 0);
    }

    #[test]
    fn all_fixed_params_converge_immediately() {
        use crate::entity::{Entity, EntityKind, PointRef};

        let entities = vec![Entity::new(EntityKind::Point, 0)];
        let constraints = vec![Constraint::Coincident(
            PointRef::Point(0),
            PointRef::Point(0),
        )];
        let mut params = vec![1.0, 2.0];
        let fixed = vec![true, true]; // all params fixed

        let result = solve(&mut params, &fixed, &entities, &constraints);
        assert!(result.converged, "all-fixed should trivially converge");
        assert_eq!(params, vec![1.0, 2.0], "fixed params should not change");
    }
}
