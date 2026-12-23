# gcs — roadmap

Possible improvements, not commitments. Roughly ordered by leverage (numerical
core first: everything else inherits its ceiling). Each item lists what exists
today, so the gap is explicit.

The survey of other solvers behind this list, the gap analysis and the phased
plan (P0–P8) are in [docs/CATCHUP_PLAN.md](docs/CATCHUP_PLAN.md) (in Chinese).
Where gcs stands against other open-source and commercial solvers today, and
the improvement items that follow, each with a measurable acceptance test and a
status, are tracked in [docs/COMPETITIVE_TRACKING.md](docs/COMPETITIVE_TRACKING.md)
(in Chinese, surveyed 2026-12-16).
Phases P0 (baseline fixes), P1 (one pipeline for the three families, an
editable model), P4 (diagnosis), P5 (dragging and staying on a branch), P6
(the 2D vocabulary) and P7.2 to P7.6 (joints, mates, large assemblies, motion,
the standard mechanisms) and P7.1 (3D sketches: workplanes, cones and tori,
distances) are done, P2 and P3 (the numerical core, elimination and decomposition)
in part; see the changelog and, for what a host has to change, [docs/MIGRATION_0.2.md](docs/MIGRATION_0.2.md) (in Chinese).

## 1. Numerical core

- **Sparse linear algebra, beyond what there is.** The diagnosis is a sparse
  elimination (`src/elimination.rs`), and from 64 columns in a component on
  steps come from conjugate gradients with a sparse Cholesky factor
  (`src/sparse_step.rs`), which leave what fills in to the dense
  factorisations, whose cost is cubic, and up to 1 000 columns what they do
  not get to (past that, where they got to is the step, C-70). The factor's order is minimum degree,
  found on the quotient graph (columns that go together taken as one) where
  joining neighbours edge by edge would cost much, and it is factored by
  supernodes (C-02: a grid of 5000 parameters held by distances is solved
  from cold in about 39 ms, 81 before). Left: no nested
  dissection; and the diagnosis still orders its elimination by minimum
  degree on the columns one by one, edge by edge, which on that grid takes
  most of its time. Taken the quotient-graph way, `diagnose()` there took 12
  ms instead of 37 and `status()` 39 instead of 94, but the order is also
  the order of its pivots, and two verdicts of the 3D inference on boxes
  drawn a thousandth off turned (`tests/infer.rs`): the rank there is
  decided too near the tolerance (see "Inference", C-05), which is to be
  mended first. What is closely knit in three dimensions fills in (the truss
  of 780 parameters: 58 ms for a diagnosis); measured
  again 2026-12-07: 0.24, 3.1 and 58 ms at 60, 240 and 780 parameters, three
  times the size nineteen times the cost, where its solve takes 0.19, 1.9 and
  7.9 ms, a 2D chain of 792 is diagnosed in 0.73 ms and an assembly of 40
  bodies in 1.2. Taken apart (2026-12-07), it is not the order: of 34 ms at
  780 parameters the order takes 1.5, the elimination 8 with hardly any fill
  (3819 entries kept for 765 columns), and the relations 19: each of the 255
  rows that depend on others is a combination of about 680 of the 1020 rows,
  so going back from each one over every step is what costs, and going back
  over only the steps a row touches (tried, the same numbers to the bit) saves
  nothing. What would: finding whether each dependent row is consistent during
  the elimination, its residual taken along, without forming its relation, and
  the dependency groups some other way;
  a solve keeps the order and the pattern of a component's factor with the
  rest of its plan (see "Reuse across re-solves"), a query works them out
  afresh; a component that stalls on contradicting equations takes a
  hundred steps.
- **Elimination of trivial equations, beyond what 2D solving does.** A 2D
  solve groups its parameters into classes by the equations that only
  alias one parameter to another or to a value, and iterates on the rest
  (`src/alias.rs`). Not yet: the 3D-geometric family. Tried (2026-12-17,
  C-05): its coincidences, held points, concentric centres, radii, equal
  radii and variable values as aliases (its axis-aligned relations are
  divided by the line's length, so they are not). A 3D sketch of lines
  meeting at their ends then solves 20–55% faster: a row of boxes of 2952
  parameters from a rough start in 4.3–4.8 ms rather than 7.2–7.4, a
  polyline of 960 in 1.0–1.25 ms rather than 1.3–1.5. But a solve lands
  elsewhere, and less exactly: a box solved with its inferred relations ends
  at 4e-11 rather than 1e-12, its reduced system small enough for the dense
  step. The 3D inference then takes a corner of 2 of the 9 rough turned
  boxes of `tests/infer.rs` (release) for redundant when it is not, and
  leaves it out. Neither checking that taking a relation out adds no
  freedom, nor polishing a singular 3D system, mends that; what has to be
  firmer first is the diagnosis's rank at such a geometry. Not taken.
  Also not yet: equations with other unit coefficients — a midpoint, a point symmetric
  about another (`p1 + p2 = 2·about`) — and points derived from an arc's
  angle, which a general linear elimination would cover; the diagnosis,
  which still factors the full system (the same reduction would shrink its
  rank-revealing factorisation, but its reports have to be mapped back to
  every constraint); and keeping the classes between solves of an
  unchanged topology (they are rebuilt per solve). A component whose
  reduced solve fails is solved a second time over every parameter, so
  that it fails exactly as it used to: a conflicting sketch pays for two
  solves.
- **Closed forms and the choice of root in small blocks.** A component
  that falls into blocks is solved block by block (`src/structure.rs`),
  and a block of up to three unknowns by plain Newton steps from where it
  stands, which settles on the root nearest to that. A point two lines or
  circles put in place (two distances, a distance and a line, a length and
  an angle, along or across a held line) has its roots in closed form
  (C-10): it takes the nearest where it stands if the steps came to
  another or to none, so the choice of root is explicit, and a point drawn
  on the line through its two centres is solved; `Sketch::construction`
  says which of a sketch's blocks are such (C-12). Not yet: closed forms of
  the blocks that move more than one point (a circle tangent to two lines,
  offsets, copies, angles at curves), the merging of rigid clusters a
  general constructive solver does (Owen, Fudos–Hoffmann) for what does not
  fall into small blocks; and a better rule for a block whose predecessors
  have moved a long way — starting it
  where it was drawn put two inconsistently drawn circle chains on the far
  side of their neighbours, and predicting its start from a linearisation
  at the start (tried) brought back the wrong configurations of the serial
  truss. The over-determined part is solved as one, which is all of an
  assembly or a braced truss, by sparse steps where it is large. The first
  solve after a change of structure pays for laying out every block
  (rectangle fields +15%). Measured (2026-12-07, the 2D corpus started from 1
  to 30 times its size off, 5748 solves and their restarts): 68 500 small
  blocks, of which the Newton steps gave up on 9, all of two unknowns, and
  those went on to the general solve; whether one landed on the farther of
  two roots was not measured (it would take every root). So the closed forms
  wait for a case that needs them.
- **Small geometry outside 2D solving.** A 2D or 3D sketch component is
  solved at any size: one smaller than a unit is held to the tolerance in
  proportion to its size, and so are the thresholds of its diagnosis
  (`tests/scale.rs`; the 3D one's angular relations, pure numbers, are held
  to it as well, and meet it). So is an assembly's, whose equations are
  lengths beside pure numbers: each is measured in its own unit (the size for
  one that moves with a body's slide, one for an angle or an alignment), in
  the solve, `status` and the diagnosis, and a `Motion`'s drives; its drags step
  in lengths already (a turn times its body's radius) and are alike at every
  size (`a_small_assembly_is_dragged_alike_at_any_size`). Not yet: an equation
  is told to be a length by
  its derivative at the start, so one that has none there (a distance between
  points that coincide) is taken for a pure number. The diagnosis allows no rounding of its own: a redundancy
  that is not a literal copy, on coordinates far from the origin, might
  read as partially redundant (not observed; an exact duplicate cancels
  exactly). Arc angles are columns in radians,
  not lengths, and have not been looked at for scale; nor is the parameter
  of a contact a length, so in a small drawing a contact slides less and its
  curve gives more (a cubic with three of its points held and one moved by a
  tenth of its width: its control points move 0.13 of the width at unit size
  and above, 0.24 at a hundredth of that).
- **Degenerate starts.** A distance-like relation whose points start in
  one place — a line of zero length given a length, a distance between
  coincident points, a point on a circle at its centre — has no gradient
  there, and the solve ends as `Stalled` (`tests/degenerate.rs`). Picking
  a direction instead (a fixed subgradient) would let such a sketch solve,
  but it is a choice about where the geometry goes, and the debug
  cross-check of the Jacobian would have to know about it; decided
  against (2026-11-13): the host separates the points first. Relations on a
  line of zero length (parallel, angle, point on line, symmetric) are met
  vacuously. Nothing keeps a radius positive: two concentric circles held
  tangent from outside are met by a radius of −1, a circle turned inside
  out, touching from inside; the solve says so (`BranchFlip`, as a sphere, a
  cylinder or a circle driven inside out in 3D does), and the solution is
  kept, as one on another branch is (`tests/degenerate.rs`). Not yet: telling
  a host that a radius went through nothing, beyond the flip.
- **Near-tangent geometry (a needle triangle).** `tests/hard_cases.rs`
  `report_needle_triangle`: `C` 2 from `A` and `1 + δ` from `B`, with `A`
  and `B` 1 apart. Three separate defects show. (1) At the default
  tolerance every `δ ≤ 1e-10` reports `Converged` with `C` wrong by up to
  its own height off the line or more: near tangency a small residual does
  not mean a small position error, and only a step-size criterion would
  notice. (2) With a tight tolerance, `δ = 1e-12` and `1e-14` run out of
  iterations, where Newton with an exact 2 × 2 solve converges in 12–21:
  the fixed regularisation `λ = 1e-10` swamps the direction whose
  eigenvalue in `JᵀJ` is about `4δ` (with `λ = 1e-20` the solver converges
  at `1e-12`). (3) At `δ = 1e-14` the normal equations' squared condition
  number shows as well: with `λ = 1e-20` one start still stalls. (2) and
  (3) are fixed: an ill-conditioned step is now taken by a rank-truncated
  QR of `J` (`a_needle_triangle_solves_at_a_tight_tolerance`).
  (1) is not a defect after all: at a tolerance of 1e-10 such a needle is
  numerically a tangency, satisfied to the tolerance, and near tangency a
  position is only determined to about the square root of the tolerance
  (times the size). The Gauss–Newton correction left at convergence is
  1e-8 to 1e-5 on the needle and up to 7.9e-5 on the corpus's tangency
  cases, which count as solved, so no step-size criterion could tell
  them apart. A host that needs the tangent point more exactly passes a
  tighter tolerance — which, at a tangency whose contact point other
  constraints pin on the circle, used to fail: the Newton step's Tikhonov
  term of 1e-10 stalled it at 1e-12 while the normal equations' pivots
  looked well conditioned; the step carries no such term now. A line
  tangent where it starts or ends on its circle (`PointOnCircle`, or a
  coincidence with an end of the arc) is solved at that point, as a
  simple root: exact, in 2–4 iterations, and diagnosed as determined.
  Still double roots, converging linearly (12–21 iterations against the
  usual 2–5) and off by up to 2e-5 at the default tolerance: a contact
  point pinned some other way (by distances, as the corpus's tangent
  family has it, or through a chain of coincidences), and two circles or
  arcs held tangent by the distance of their centres (`CircleCircleTangent`,
  `ArcArcTangent`) that also share a point. `TangentAt` at the shared point
  is the regular form of those; the older constraints are not turned into
  it on their own, as `Tangent` is.
- **Hard starts.** (A dogleg that runs out of iterations is solved once more
  from its start with Levenberg–Marquardt steps; assemblies have
  `PoseSolveOptions::restarts` for loops that stall, and sketches
  `SolveOptions::restarts`, which solve 15 of the 2D corpus's 17 far starts
  that still fail. Not yet: a limit that is past after one is not tried from
  elsewhere; one in thirty random linkages of 20 bodies with six ball loops
  is not solved with five restarts; and there is no BFGS after the damped
  steps, which nothing measured has asked for.) The dogleg's radius is
  measured in the raw parameter vector, where a length and an angle weigh
  the same, and there is no homotopy/continuation path for starts far from
  any solution. A long serial chain from a large perturbation is solved
  block by block, three unknowns at a time (`tests/hard_cases.rs` prints
  the table: 260 points drawn off by 0.2 in 1014 iterations in all).
- **Parallelism inside one component.** Feature `rayon` solves separate
  connected components on separate threads, and only when there is
  enough to share out (192 equations or more; see `benches/BASELINE.md`).
  A sketch that is one large component gains nothing from it: there the
  time is the dense factorisation of the normal matrix, which a sparse or
  block factorisation would parallelise better than the per-constraint
  residuals would (they are a few percent of such a solve). With the
  feature, small assemblies pay 5–14% for the lock of the rigid family's
  evaluation cache; a cache owned by each task would avoid it.

## 2. Diagnostics and degrees of freedom

- **Diagnosis per entity.** `diagnose()` is public and reports
  redundant / conflicting / partially-redundant constraints,
  `dependency_groups` and per-parameter mobility (`Sketch::mobility`,
  `SpaceSketch::mobility`, which counts no way a parameter is stored as a
  motion; assemblies: `assembly_mobility`, per body coordinate). A status per entity (`status()`) and a geometric
  description of the remaining freedom (`freedoms()`: translate along,
  rotate about, resize, with and without the rest held) are there. Left:
  the 3D sketch has no labelled corpus of freedoms beyond `tests/freedom.rs`;
  the conflicting cases of the assembly corpus are only checked against
  their status, not against labelled motions.
- **Driven dimensions.** `sensitivities()` (all three families) factors
  the components it reaches on every call; a probe that keeps the
  factorisation for many driven dimensions (as `what_if` does) is not
  there. First order only: at a singular configuration (an exact
  tangency) the derivative is that of the linearisation.
- **Automatic dimensioning.** `auto_dimensions()` (2D and 3D sketches)
  offers dimensions only, in a fixed order; `assembly_auto_dimensions` drives
  of the joints' coordinates, a body held where it is, and distances from a
  body's points to a held one's (all 15 free cases of the assembly corpus come
  out defined). Left: geometric relations (horizontal, vertical, coincident
  where the geometry already has them); a preference for dimensions a person
  would draw (chained, baseline, symmetric) rather than distances from one
  datum; where a cylinder's axis is in 3D (the way it runs, by its angles to
  the axes, and a spline's control points are offered since C-75); mates
  rather than distances for an
  assembly (a face's plane against a held one's), which needs its faces.
- **What-if.** `what_if().would_add()` agrees with the diagnosis on every
  candidate tried (2D corpus, an assembly sample, 3D fixtures). Left: it
  does not apply the witness of `status()` (a redundant answer may be
  singular there, as `advise` now tells) nor the removability test; a candidate on a large component
  pays for a diagnosis of it (8 to 30 ms of 500 bodies), where its rows could be
  put through the elimination that is there already.
- **Conflict localization.** `conflicts()` (all three families) gives
  minimal conflicting sets with a suggestion each, by a deletion filter of
  solves; a test whose solve stalls is tried again from a start nudged
  off the geometry, so a start with no slope (perpendicular axes a
  concentric mate must align, coincident points given a distance) is not
  a conflict. Left: a set that can be met only far from here still counts
  as conflicting (one nudge, one seed); a component that only stalls has
  no conflict while its own solve still stalls (see "Degenerate starts");
  no fixture ends a test as `Singular`, so retrying on that status is
  untested. The cost is a solve per member of each set (two for a member
  whose test stalls); measured on large models (C-26, `benches/BASELINE.md`)
  it stays well under 100 ms (a 2D chain of 1800 parameters with a conflict
  15 ms, an assembly chain of 500 bodies 11-14 ms), so QuickXplain, which
  would need fewer solves, has not been needed.
- **Choosing a solution.** A solve keeps the side every constraint is drawn
  on, a drag does not cross over, `Sketch::flip(c)` puts one constraint on
  its other side, and `Sketch::flip_turn(a, b, c)` turns three points the
  other way round for a branch no constraint has a side for (a four-bar's
  elbow), `flip_all` several at once and `restore_sides` all that turned
  since a snapshot, and `solve_near` solves from a help point; 2D. A 3D
  sketch flips lines (`SpaceSketch::flip`); an assembly's alignment is a
  mate's `flipped`. Left: in 3D sketches several flips at once, side
  snapshots and help points, and flips of a sphere's side of a plane or an
  inner tangency's which-is-inside; the basic assembly `Parallel` and
  `Concentric` (either way round) have no flag, a mate does; `Collinear`,
  `EqualAngle`, an inner tangency's which-is-inside and an offset have a
  side and no flip; the two sides of a signed dimension are its value; no
  constraint holds a branch like the elbow (solves and drags kept it in
  every 2D measurement, but one that came out on the other would not say
  so); the sides a sketch is meant to have are a snapshot the host keeps
  (`Sketch::sides`) and puts back after a solve (`restore_sides`), not a flag
  on the constraint that every solve reads; several flips together try each
  its own way round, all one way and all the other, not every mix; flips
  are a call of the agent requests (`flip`, and of a 2D sketch on its own
  `flip_all`, `flip_turn`, the query `sides` and `restore_sides`), not of the
  plain interchange request; a help point is a
  place to put a point the sketch stores, not a derived one (an arc's end)
  nor one given beside a constraint, as DCM's are.
- **Diagnosis away from the current point.** The analysis linearizes at the
  current parameters, so a configuration that is singular only where it
  stands (exact tangency) reads as redundant, and a dependency that only
  holds on the solution reads as conflicting where the geometry has not
  been solved yet. The second is settled by a solve: a component that reads
  as conflicting is solved on a copy and read where the solve leaves it
  (all three families, `diagnose`, `status`, `would_add`); in a 2D or a 3D
  sketch (with workplanes or not), when it stalls, again from a nudge of those
  components, as `conflicts()` does a test (a start with no slope, two points
  in one place given a distance twice, read conflicting; assemblies read it
  right as they were). Left: a real conflict costs a failed solve (two, where
  the first stalls) on every `diagnose` and every conflicting what-if answer.
  `status()` tells the
  first apart at a witness configuration (`ConstraintStatus::Singular`), in
  2D, in 3D and in assemblies (where it costs a solve of the witness when
  something is dependent: a 3D truss of 780 parameters 94 → 103 ms, an
  assembly chain of 100 bodies 2.2 → 2.5 ms), and advice does not take such a
  constraint out. Left: a 3D sketch with workplanes; held geometry is not
  moved for the witness, so a singularity that comes from where a held
  entity sits together with a geometric relation is not told apart; the
  witness is one fixed pseudo-random configuration; neither the 3D nor the
  assembly corpus has a singular case.

- **Advice, beyond what there is.** `Sketch::advise`, `SpaceSketch::advise`
  and `advise_assembly` say what is wrong and give the edits that mend it, an
  assembly that can still move the drives and dimensions that define it. A
  value it offers is checked where the model solved without that dimension.
  On a 2D chain of 1800 parameters with a conflict it takes 34 ms, an
  assembly chain of 500 bodies 33-41 ms. A braced 3D truss of 780 parameters
  takes 164-196 ms, 125 of them in `status`, which tells the 255 redundant
  ties from ones that are dependent only where the geometry stands. Not
  yet: those a workplane's sketch still needs in a 3D sketch's advice.
- **Alternatives, beyond what there is.** `Sketch::alternatives`,
  `SpaceSketch::alternatives` and `assembly_alternatives` offer the nearest
  other solutions of a model with no freedom left, from flips (of a sketch)
  and starts around it. Not yet: an assembly's mates turned over as flips
  (only starts find its other ways); a sketch that can still move (its solutions are a continuum: alternatives up to its free
  motions); telling the turned-over and the self-crossing from the rest; a
  search that is sure to find a given one (a homotopy).
- **Derivatives, beyond what there is.** `Sketch::derivatives`,
  `SpaceSketch::derivatives` and `assembly_derivatives` give how every
  parameter (every body's move and turn) follows the dimensions;
  `solve_variants` is of every family; of a 2D sketch, the second
  derivatives with respect to a dimension (`Sketch::second_derivatives`) and
  the sensitivities of many reference dimensions from one factorisation
  (`Sketch::sensitivity_probe`, C-27). Not yet: a 3D dimension of more than
  one equation as a driver (none has a value now); second derivatives and a
  probe of 3D sketches and assemblies, and in the protocol; mixed second
  derivatives (of two dimensions); derivatives of what a parameter is not (a
  derived point, an arc's end: `sensitivities` of a dimension that measures
  it).
- **Inference, beyond what there is.** `Sketch::infer` and
  `SpaceSketch::infer` offer the relations a rough 2D or 3D drawing nearly
  has; a spline's control points, a circle touching where a line goes on,
  points mirrored in a centre line and a tolerance of a pixel
  (`Tolerances::screen`) among them (C-33). Not yet: assemblies (a mate is
  between faces a body does not have, so there is nothing to read one from);
  in 3D tangencies, cones, tori and circles' planes; a 2D sketch's offsets, a
  point level with a line's end (only centres and points alone are aligned),
  symmetry in a line that is not construction (rows of like features are
  mirrored by chance in their own sides, and fight the rest). Of a closed
  figure whose equal sides are read too, the least confident of the loop goes,
  at times a joint, and it solves open: with a tolerance of a pixel, 19 joints
  in 20 of small squares of a large drawing come back (3 in 4 by a share).

## 3. Constraint vocabulary

- **2D:** hyperbolas and parabolas are pieces only: a whole branch has no
  end to draw. A focus of an ellipse is a square root of the difference of
  the squares of its radii, which has no derivative where the ellipse is a
  circle; it is taken to move as fast as where they are a hundred-millionth
  apart, and a focus asked of a circle that is to become an ellipse comes
  slowly off its centre. A hyperbola or a parabola meets a line along an
  asymptote or the axis only at infinity, and a solve from far off can run
  off towards it and stop where the numbers do, converged to precision
  (`alternatives` leaves such out; a plain solve reports it as it is). An
  arc of exactly one whole turn has a length of zero. A contact is no handle
  for a drag.
- **Limits, beyond what there is:** one between two dimensions (this no
  longer than that: a variable for the difference, with a range, says it); a
  range whose ends are expressions. Of 3200 random sets of ranges that can be
  kept 41 were not: a solve from where the geometry stands can end between two
  limits that pull against each other. The 3D sketch's ranges and priorities
  (`SpaceSketch::set_constraint_limits`, `set_constraint_priority`) go by the
  2D rules; an angle in space is from nothing to a half turn and its range does
  not go round, and an angle's equation compares cosines, whose slope is
  nothing at nothing and at a half turn, so a range that ends there is held at
  a double root.
- **Splines (2D), beyond what there is:** a closed spline through fit points
  (`Spline::through_closed`, `Sketch::add_closed_spline_through`: the
  periodic one, written as an open one whose ends are held together with
  their derivatives), a spline fitted to samples within a tolerance
  (`Spline::fitted`), a knot inserted and the degree raised
  (`Spline::with_knot`, `Spline::elevated`), and joints smooth to the third
  order (`Constraint::EqualCurvatureRateAt`, G3) are there (C-17). Not yet: a
  closed spline a contact can go round past where it closes; a knot inserted
  into or the degree raised of a spline in a sketch, its constraints carried
  over (the operations make a new spline for the host to put in). Of 4000 joints without a jump in curvature drawn at random, 18 came
  out with the spline leaving its joint the other way, as `BranchFlip`. A
  handle's rate (`DerivativeAt`) is a value the host gives anew when the
  points move, not one worked out from the chords in the solve; and a spline
  with handles is the curve through its points with their derivatives, much
  the same as the one without, not a piecewise Bézier curve.
- **Curves taken out of a sketch (`gcs::curves`):** `nearest` and `extremes`
  on an ellipse, a spline or an offset look at 64 places a piece and close in
  between them, so a low of the distance in a hollow narrower than that, or a
  place where `C' · n` touches nothing without changing sign, can be missed;
  a piece's polynomial could be solved instead. Not in the bindings yet.
- **3D geometric (`space3d`):** a point on a torus, on a Bézier surface
  patch and on a B-spline or NURBS surface of many pieces
  (`SpaceSketch::add_nurbs_surface`, a piece of a sphere or a cylinder
  exactly), and its signed distance from any surface (C-21), are there. Not
  yet: a curve on a surface; a surface's own dimensions (its area, a
  curvature); more plane/angle families. A 3D spline is a Bézier curve or a
  B-spline or NURBS curve of many pieces (`SpaceSketch::add_nurbs_spline`, a
  circle exactly); a point is put on it and at its ends, and its control
  points are points, but the 2D spline's own dimensions (its derivative at a
  point, its curvature, joints of G1 to G3) are not in 3D.
- **Workplanes, beyond what there is:** a plane that moves set on a plane entity
  of the 3D sketch, or its normal named by a 3D constraint (its frame is a
  point to the constraints, not a direction); a drag of a sketch with
  workplanes that stops at limits, and weighs variables by what they cost as
  one without does; on a plane solved with the 3D sketch, variables without a
  value (of the plane's sketch or of the 3D sketch) set from the geometry
  before the solve, and a witness that tells `Singular` from `Redundant` in
  `status()`.
- **Which constraint is named.** Of constraints that repeat each other,
  `redundant` and `conflicting` name the one that was added last where it takes
  enough part in the relation to be a pivot: 96% of the time in the test suite.
- **Rigid pose (`rigid3d`):** a sub-assembly put in at a scale as a whole (its
  bodies' places with their sizes; each body can be scaled, see
  `set_component_scale`); a cone or a torus touching a cylinder or each
  other (but for two cones as wide, one in the other), the off-axis line
  contact of two cones as wide (interference and clearance of convex shapes
  and of closed meshes of triangles, and a drive or a drag that stops at
  contact, are there: C-22; how far a mesh goes into another shape is the
  depth of the deepest point found, never more than the least way to part
  them, and of a ball inside one, less: its centre's). A cam or a path runs on a curve
  in a plane (a 3D curve is not one yet), and a cam's follower is a roller or
  an edge: a flat-faced follower is a mate of a plane on the curve, which there
  is not. A solve reads an angle of a coupling within a turn: of a belt whose
  ratio is no whole number, how many turns the pulleys have made is only in a
  `Motion`. A sub-assembly is a copy: an edit of the assembly it was
  taken from does not reach it, and its own sub-assemblies come in as its
  bodies (their names under its name), not as sub-assemblies of their own;
  a body of a rigid group stands where the group has it, and a pose given
  to it otherwise is overwritten at the next solve. A symmetric mate whose
  mirror is the free body between two planes comes together from 98% of random starts within the
  default 100 iterations (all of them within 2000); with a face's body free it
  is all of them, as it is for points. A width mate is the middle of two faces mated to the middle of
  two others (`Face::middle`); an edge is a cylinder of no radius and a vertex
  a sphere of none. A gap or an angle with a range is `TouchWithin` and
  `AngleWithin`, and is held at an end as a joint limit is: where the solve
  comes out, not on the way there. A slot mate is two mates: the pin's axis on
  the middle of the walls, and a range from the slot's end. A ball joint is
  kept in a cone by a limit of its tilt (`Coordinate::Tilt`, C-20), and driven
  by it; at the cone's tip the tilt has no slope. A solve is held at a limit
  where it comes out, not on the way there; a `Motion`, driven or dragged,
  stops at one on the way (`tests/ball_cone.rs`).
- **Curves of the host's (2D), beyond what there is:** a contact on one is
  dragged by a point held to it, not itself (a drag pulls a point by what it
  stores, and the curve stores nothing); inference does not read the
  construction mark yet (Fusion's AutoConstrain does), nor does a profile;
  a curve of the host's in 3D is not there.
- **Offsets (2D), beyond what there is:** the loops an offset has where its curve
  bends more than one over the distance are not cut off, an arc round a corner is
  the host's to add, and so is leaving out a piece that has vanished; an offset
  cannot be copied (its original can, and that offset).
- **Copies and groups, beyond what there is:** a group that can be scaled; a
  copy of a contact; a rigid group of the 3D sketch. The 3D sketch has copies
  (`SpaceSketch::add_copy`: mirrored in a plane, moved, turned about a line),
  but a circle or an arc, whose plane is its frame and no parameter, is only
  moved; what a turned copy measures is its angle at the turn nearest nothing,
  and a copy whose direction came out against its image's (which the two
  equations of a parallel allow) measures that part half a turn off. Testing
  one more constraint against a large group (`what_if`) still factors all of it
  once.
- **Variables and expressions, beyond what there is:** the assemblies. The 3D
  sketch has them as the 2D one does (`SpaceSketch::add_variable`,
  `set_constraint_expression`; what a value changes is the slope of what its
  equation compares, a cosine of an angle); a 3D expression has the 3D
  sketch's variables, not those of a workplane's sketch, nor the other way
  round. The target of a `Fixed` cannot be an expression; two axis distances
  can (in 3D, three distances along directions).
- **A held point moved far, with the drawing held otherwise too.** A
  drawing moved by its holds is moved with them before a solve when it was
  solved, or is off its other constraints by much less than its holds moved
  (a tenth: drawn roughly, and moved), 2D and 3D; from there, every side is as
  it was drawn (both corpora, moved 1000 off: all that are moved with their
  holds come out where their solution moved with them does). A drawing that a
  hold that has not moved or a held point anchors as well, one with a 3D plane
  in it (whose distance from the origin a move changes), and one moved by
  holds that do not agree as it is drawn (four of the 2D corpus's copies), are
  solved from where they are, and can come out on another side, which the
  solve says (`BranchFlip`); a walk of the target of a `Fixed`, as a dimension
  is walked, would reach some of those.

## 4. API and engineering

- **What a drag session still owes.** `begin_drag` / `drag_to` /
  `end_drag` (2D) keep the constraints hard and track the cursor over the
  motions they leave free, hold the configuration to the branch it
  started on and stop short of the edge of their reach (sliding along it),
  but: the edge is kept by a mobility margin, so a cursor out of reach is
  followed to within about 2e-4 of the furthest point (on a drawing ten
  across, over a few frames; a single frame that jumps far out ends up to
  2e-3 short), not to it; a frame that starts on the edge and comes back
  inside can need one more frame to arrive; the slope of a mobility near
  the edge is a finite difference, one extra handle map per direction; a
  redundant chain pulled far out in one frame gets less far than before
  (a turned-round direction there is an overshoot, and is refused), and
  the frames after finish the walk; the frame budget of a millisecond
  holds where the corrector has little to do (forty free rectangles in
  one component, 642 columns: 0.26 ms a frame) and not where it iterates
  (the same with each diagonal held: about 2.6 ms, eight substeps each
  solving the component, 0.2 ms apiece, and taking a handle map, 0.13 ms,
  and a cursor it can reach left up to 9.5e-6 short at the end of a frame
  — as before the predictor went sparse: the walk's tracking converges
  slowly there, not looked into), nor on a large under-determined component, whose
  corrector is the dense QR of "Sparse linear algebra"; the corrector
  re-solves the whole component rather than only the blocks the
  predictor moved; `begin_drag` takes the first handle map (0.6–0.9 ms
  on those 642 columns, against about 0.1 before); a frame solves at
  the full tolerance throughout, with no coarse pass while the cursor
  moves (a frame can be given a budget of iterations, `Drag::within`, and
  stops on a solution short of its cursor when it has spent it); a soft
  dimension gives way to a drag and takes the value it measures at the end
  (a weak dimension), but a soft relation is kept while a drag runs, so a
  wish that cannot be met still fails every frame; a constraint added while
  a drag runs makes the next frame work the structure out again (2.0 ms
  against 0.65 on forty rectangles), which is what a new constraint needs. A
  3D sketch is dragged by `SpaceSketch::begin_drag` (a cursor a point or the
  line under a pixel; weak dimensions let go and limits stopped at, as in 2D):
  not yet with workplanes, nor with weights, and its
  handle map takes no gauge (a way a plane is stored moves no handle, so the
  shortest motion leaves it alone, and the planes are put back to unit
  normals after each frame). Assemblies are dragged by
  `rigid3d::Motion`, which follows the constraints over each substep as well
  (`crate::follow`) and goes straight over a place where two branches cross; the
  2D drag does not, and keeps off the places where its handles lose a direction by
  the margin above.
- **What walking a dimension jump still owes.** A solve that cannot reach
  a new dimension value in one go walks there a step at a time (2D and
  3D-geometric), and an assembly is driven by `rigid3d::Motion`, but: a
  plain solve of an assembly does not walk, nor does a localized solve, so a host that
  re-solves by selection gets the single attempt; the walk is driven by
  value changes alone, so adding or replacing a constraint is not walked
  to even where it would help; and no measurement of how much 3D-geometric
  jumps gain exists, since that family's corpus is hand-written and cannot
  be swept dimension by dimension the way the 2D one is.
- **Round trips of under-defined sketches.** A dimension changed and
  changed back leaves the free motions of an under-defined sketch where
  the path took them: a solve moves them as little as it can from where
  they stand and keeps no memory of where they were (2D corpus, every
  dimension swept to twice its value and back: worst 2.2e-3; the SSS
  triangle of `tests/persistence.rs` with its base free, jumped from 5 to
  0.6 and back: 0.66). Its branch is kept. Coming back would need the
  configuration before the change to be remembered and solved from.
- **Dimensions as objects.** A dimension's value lives inside its
  constraint. Sharing one value between several constraints, or binding it
  to a variable or an expression, needs a dimension table on top.
- **Warm start as a first-class API** across all three families (rigid-pose
  already has `solve_from`; 2D/3D geometric solve from the current
  parameters).
- **One options/result type.** The families' options and results say the
  same under the same names — `tolerance` (an RMS, 1e-10 by default),
  `max_iterations`, `on_failure`; `converged`, `status`, `residual` (an
  RMS), `iterations` — but are two types each: the pose result carries the
  poses, and the pose options three knobs more (`PoseSolveOptions::from` a
  `SolveOptions` takes the three over).
- **A builder API** for constraints and failing constraint ids in the
  result (today `SolveStatus` says why a solve failed, not where).
- **Serde coverage audit** under the `serde` feature: every public data type
  should round-trip (the corpus tests cover part of this).
- **Target support:** `wasm32-unknown-unknown` is built and run in CI, solving
  as a native build does to the last bit (C-39). Left: `no_std` feasibility
  (glam and libm are the only dependencies).
- **`f32` variant** behind a feature for memory-constrained hosts.

## 5. Performance

- **A sliding contact on a long spline in the Jacobian with fewer control
  points.** A point at a place that stays where it is (a held fit point, an
  end) lists only the control points that have a share there, and a spline
  through many of those is a band. A contact that slides lists every control
  point, zeros and all, so that the pattern laid out once per solve holds
  wherever along the curve it goes: many sliding contacts on a spline of many
  control points make a dense system. A layout made again when a place moves
  into another piece would make that a band as well.
- **A benchmark regression gate.** `cargo bench` runs a criterion harness
  (`benches/solve.rs`) and `benches/BASELINE.md` records the numbers, but
  nothing fails a change that makes them worse yet. Wall-clock gates on
  shared CI runners are noisy; a base-vs-head comparison in one job is the
  usual answer.
- **Reuse across re-solves, beyond what there is.** A 2D sketch, a 3D
  sketch without workplanes and an assembly keep their components and, per
  component, the columns its equations list, its layouts, the step space of
  its alias classes and the order and pattern of its sparse factor from one
  solve to the next while the structure holds (`system::Plans`, keyed by the
  topology revision and a digest of what a host may edit directly). Not
  yet: a 3D sketch with workplanes lays out what is solved together afresh
  every solve; drags and motions make plans of their own for each session;
  what depends on the dimension values is still recomputed every time (the
  offsets of the alias classes, the size of each component); and every
  query, the diagnosis above all, works out its order and pattern afresh.
  What is left of a re-solve of the 500-body chain after a change of one
  value (5 ms) has not been taken apart.
- **The remaining allocations of an iteration.** Each step still allocates
  its normal matrix (one buffer) and a few vectors of length n (gradient,
  steps, trial residuals, saved parameters): 359 allocations in all on the
  54-parameter chain, outside work included — at most about 9% of that
  solve at 40 ns each, and negligible at larger sizes. Reusing them means
  threading a workspace through the linear model, the polish and the step
  space; not done until a measurement says it is worth it.

## 6. Testing and assurance

- **Property-based tests, beyond what there is.** `tests/properties.rs` checks
  the invariants on systems drawn at random, the same cases on every run; with
  `GCS_PROPTEST_SEED=<n>` explores other cases (seeds 1 to 12 pass at twenty
  times the cases). Its 2D sketches have arcs, ellipses and splines, limits,
  soft constraints and expressions of variables among them, its 3D ones an arc,
  a spline, limits, soft constraints and expressions (of 96 2D cases about half
  have each kind of curve, a fifth limits, soft constraints or expressions;
  four in five converge). Left: a point drawn exactly at the centre of the
  circle it is to be on stalls, as the distance to the centre has no direction
  there; no hyperbolas, parabolas, copies, offsets or workplanes are drawn, no
  drags made, and the assemblies are chains of distances. A failing case is
  stored (`tests/properties.proptest-regressions`, eight of them) and replayed
  first by every run after, so one found exploring stays a test once the file
  is committed.
- **The 3D sketch corpus** is 204 generated cases in seventeen families with
  gates on rates (`tests/space3d_corpus.rs`; a family with a range, one with
  soft constraints, one whose distances are expressions of variables, one with a
  copy, and cylinders, cones, tori, splines and workplanes that move, every
  limit kept and every level met that can be), and every case left free is
  dragged out and back, beside the handwritten tests there. Left: it is small
  next to the 2D corpus (564) and the assembly one (391); a cone or a torus
  left free is not dragged (no point of it moves).
- **Branch stability** is counted on the three corpora (`branch_stability`;
  `benches/BASELINE.md`). Left: nine trips of assemblies turn over without
  saying, eight a right angle made ten times that (a half turn, where the two
  ways round meet) and one a drive, which is not walked; a jump is checked for
  having turned back only when it is to more than three times its value or less
  than a third (the check costs the derivatives once).
- **A gate on performance.** `tests/work.rs` fails when a benchmark fixture
  takes more Newton iterations than `benches/work.json` records; and CI's
  time gate (`tools/timegate.py`, C-52) runs the benchmarks of
  `benches/solve.rs` built from the commit before and from this one in turns
  on one machine, and fails when one is slower by more than 30% at its
  fastest of three rounds. Left: a count of instructions, which a shared
  machine does not make noisy, to gate tighter than that.
- **Differential testing.** Against ezpz and FreeCAD's planegcs it is done,
  by hand (`tools/vs-ezpz`, `tools/vs-planegcs`, on the 2D corpus's
  solver-neutral export, `tests/corpus/planegcs_export.json`), and against
  OndselSolver on the assembly corpus (`tools/vs-ondsel`, a C++ driver built
  against its source); the results in `benches/BASELINE.md`. Left: the export
  has no ellipses, conics, contacts or splines yet, which planegcs has; mates
  of faces, gears and limits are not given to OndselSolver (it has no such
  joints, or not the same); the 3D sketch family has no counterpart; none of
  it runs in CI.
- **Models people made.** `cargo xtask corpus` fetches public corpora (pinned
  in `xtask/sources.toml`), converts them and reports gcs on them; the data
  stays outside the repository. AutoMate's 244 117 converted Onshape
  assemblies are measured (`benches/BASELINE.md`), and 40 of them are a test
  (`tests/real_assemblies.rs`); so are the FreeCAD parts library's 8 324
  converted sketches (CC-BY 3.0, 99.99% of their constraints converted, 40
  of them a test with their authors credited, `tests/real_sketches.rs`;
  from 0.01 off 4 of those met as stored do not solve again, and 329 of the
  7 679 with nothing left free do not come back, 149 of them because the
  start turned over a piece shorter than it is off, which says nothing of
  which way the piece goes); so are the groups of SolveSpace's own test
  models drawn in a workplane (173; those free in 3D are counted, not
  converted, though gcs's 3D sketch has most of what they ask for); and so
  are 366 042 of SketchGraphs' Onshape
  sketches, whose constraints gcs's vocabulary has 99.47% of (P6 asked for
  99%; 99.56% since distances to the far side of a circle are in it and a
  conic is counted as the spline it is, C-68). What they found is open: 6
  assemblies and 344 sketches met as
  stored with no conflict that do not solve again from 0.01 off (715
  before a turn of an arc's end was weighed as the length of arc it sweeps,
  C-74, most of the more arcs longer than the start is off that collapsed,
  slots and fillets; 298 before an arc's ends were drawn off along it, by
  a length, where they were turned by it as an angle, which in metres
  hardly moved them, C-73; 290 before the report judged a sketch as stored
  without a solve, which had read eight as not met, C-47; 332 and
  383 before redundant constraints that disagree a little were met as
  nearly as they agree, C-64, 326 sketches before a small drawing was
  solved as one a unit across, C-71, and 311 before what collapsed was
  solved again whatever a failure leaves, C-69, 296 before a distance of
  nothing was read as a coincidence, C-72, and 287, of 1 214 fewer
  sketches, before far sides were read, C-68; 4 of the 6 assemblies have
  a part kilometres away, so the start puts the rest kilometres off), the
  sketches mostly from starts off by more than the piece that collapses is
  long; then solves that stall where no step lowers what is left, from
  starts that say little of where a short piece goes (restarts solve half
  of them, often not as drawn), and solves that crawl to a solution where
  an equation has no slope, a gap that closes (two circles held
  concentric by a distance) or the direction of a line a thousandth of the
  drawing long (46 run out of iterations from 0.01 off with arcs drawn off
  along them, C-73, C-74; a distance of nothing between points read as a
  coincidence took ten off, C-72; neither more iterations, a second-order
  correction, a trust region scaled per column nor damped steps from where
  the dogleg stopped solve half of them); large sketches whose trust
  region closes in step by step, 7 of them still at it after 10 s.
  Onshape's conics are gcs's rational quadratic splines, but are not
  converted (no spline is), and a
  conic whose `rho` is to be solved for is not one (a spline's weights are
  data); a line a fillet has cut down to nothing keeps its direction in
  Onshape, which a line of gcs, from its ends, has not (C-68).
  A 3D sketch smaller than a unit still takes its numbers of no unit (the
  angles of its arcs, a cone's angle, the directions of normals and axes)
  in their own unit (C-71 did the 2D ones; C-74 weighs a 2D arc's end by
  the length it sweeps). Left:
  offsets, patterns, splines and ellipses of SketchGraphs are not converted;
  FreeCAD's parts library and SolveSpace's tests; no real sketch is a test
  (SketchGraphs' may not be passed on); none of it in CI.
- **Fuzzing.** `fuzz/` has a target for a request of each family and one for
  reading a document (C-48; an hour of each found nothing, CI fuzzes each a
  minute). Left: the residual and Jacobian paths with degenerate geometry are
  reached only through requests, not driven from bytes directly; the targets
  are not structure-aware (a request is JSON text that the fuzzer mutates);
  a drive frame takes as long as its way is (2770 radians: 0.19 s), with no
  limit in time in the protocol.

## 7. Documentation and community

- **A guide, beyond what there is.** The README, the module documentation
  (each with a worked example that is tested), `examples/` (one per family, a
  drag, a solve log and an editor's session) and `docs/EMBEDDING.md` (an
  editor's loop: ids, what to show, drags, undo, deletion, saving) are the
  guide; `docs/FROM_PLANEGCS.md` and its translator take a planegcs host over
  (C-41). Not yet: the same walk-through for a 3D sketch and an assembly, and a
  translator from other solvers' formats (SolveSpace's, OndselSolver's).
- **`CHANGELOG.md` discipline** and an explicit semver policy
  (0.x: breaking changes allowed with a changelog entry).
- **Publish to crates.io** + docs.rs (the manifest already carries the
  metadata; a first `0.1.x` release is the gate).

## 8. Interoperability

- **Interchange, beyond what there is.** `gcs::interchange` writes systems and
  solve logs as versioned JSON in the shapes of the serde types, with a JSON
  Schema of them (`schema/`) and the names a host gives (`gcs::names`). Not yet:
  logs of drags, of a `Motion` and of
  the queries (diagnosis, conflicts); systems with numbers that are not finite.
- **Bindings, beyond what there is.** C, WebAssembly and Python take JSON
  requests (`bindings/`), edits and queries by name of every family among them
  (`gcs_host::agent`, and the MCP server `gcs.mcp` over them), and the
  WebAssembly and Python ones have a typed class of each family (C-40):
  `Sketch` and `SpaceSketch` (with its workplanes) with drags, `Assembly` with
  a `Motion` that drives and drags it frame by frame, each taking one edit or
  query of a request at a time as well, so that what it has no call for
  (splines, offsets, copies, rigid groups, expressions) is there by name.
  Drags of either sketch and an assembly's `Motion` are also edits whose
  frames are all in one request, which holds no session; a workplane is
  called by its number or its name, and an outline is offset with its corners
  (`add_offset`), by name (C-61). Not yet: a drag of a 3D sketch with
  workplanes that stops at limits (the solve at its end meets them); a type
  for each constraint kind
  rather than one for all; an npm package and wheels for every platform (CI
  makes the Linux one); the C ABI typed as well.
