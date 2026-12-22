# From planegcs to gcs

planegcs is FreeCAD's 2D constraint solver. Its web build,
[`@salusoft89/planegcs`](https://www.npmjs.com/package/@salusoft89/planegcs),
takes a sketch as JSON primitives that name each other by id: points, lines,
circles, arcs, conics and B-splines, and 83 kinds of constraint. This page
maps each to gcs, for a host moving over.

The map is also a program: [`bindings/wasm/planegcs.mjs`](../bindings/wasm/planegcs.mjs)
turns planegcs primitives into the edits of a gcs request, and a gcs answer
back into primitives. [`tools/vs-planegcs/migration.mjs`](../tools/vs-planegcs/migration.mjs)
runs 74 small sketches, one or more for each kind it translates, through both
solvers (planegcs 1.3.0, installed by hand: it is LGPL and not part of gcs).
Each solver solves from where the sketch is drawn, then from the other's
answer, which it has to take as solved without moving. Both count the same
degrees of freedom; where the sketch is determined, the two answers agree to
1e-7. The answers are kept in [`bindings/wasm/planegcs_cases.json`](../bindings/wasm/planegcs_cases.json),
and [`planegcs_check.mjs`](../bindings/wasm/planegcs_check.mjs) holds every
build of the binding to them, without planegcs (gate step 8 and CI).

## Using the translator

```js
import { request } from "./pkg/gcs_wasm.js";
import { fromPlanegcs, applySolution, idOf } from "./planegcs.mjs";

// planegcs:  gcs_wrapper.push_primitives_and_params(primitives);
//            gcs_wrapper.solve(); gcs_wrapper.apply_solution();
const { edits, skipped } = fromPlanegcs(primitives);
const answer = JSON.parse(request(JSON.stringify({
  format: "gcs", version: 1, request: "edit",
  edits: [...edits, { edit: "solve" }],
})));
const solved = applySolution(primitives, answer.model);
// What a diagnosis names, as planegcs ids:
const asked = JSON.parse(request(JSON.stringify({
  format: "gcs", version: 1, request: "query", model: answer.model,
  queries: [{ query: "conflicts" }],
})));
// … each name in it through idOf(name)
```

`skipped` lists what has no counterpart in gcs, with why (section 5). Keep
`answer.model` between calls rather than translating again: a later edit is
one more request on it (`set_value` of a dimension, a `drag`, a `solve`).

## 1. The model

| planegcs | gcs |
|---|---|
| a primitive's `id` | the name of the entity, or of the (first) constraint, made from it. Names are what requests call things by, and what answers say |
| `point` | a point (`add_point`), held if `fixed` (`fix`) |
| a point a line, circle or arc names (`p1_id`, `c_id`, `start_id`, …) | a line, circle and arc have their own points in gcs (`LineStart`, `Center`, `ArcStart`, …). The translator keeps planegcs's points as points and makes the curve's own coincident with them (`3~start`, `3~centre`, …): planegcs's degrees of freedom exactly, and every planegcs point id still a point. A host writing gcs directly drops the extra points and refers to the curve's |
| `{ type: "param", name, value }` | a variable of that name (`add_variable`), held at its value by a `VariableValue` constraint of the same name; a dimension that names it follows it (`set_expression`). `set_sketch_param(name, v)` is `{ "edit": "set_value", "constraint": name, "value": v }` |
| a value that is a number | the dimension's value |
| a value that is an object param, `{ o_id, prop }` | only as `equal`, `difference` and `tangent_circumf` use them (below); gcs dimensions are numbers or expressions over variables |
| `driving: false` | not translated: in gcs a reference dimension is a measurement (`measure`, `measure_constraint`), not a constraint |
| `temporary: true` | not translated: a temporary constraint is planegcs's drag; gcs drags with `begin_drag` / `drag_to` / `end_drag` (the typed `Sketch`) or the `drag` edit |
| `scale` | none: gcs scales every equation to a length itself |
| `internalalignment` (of `equal`) | none needed |

## 2. Geometry

| planegcs | gcs | Notes |
|---|---|---|
| `point` | `add_point` | |
| `line` | `add_line` | its ends coincident with `p1_id`, `p2_id` |
| `circle` | `add_circle` | centre coincident with `c_id` |
| `arc` (and `arc_rules`) | `add_arc` | same angles, counter-clockwise from start to end; centre and ends coincident with `c_id`, `start_id`, `end_id`. A gcs arc keeps its ends on it: `arc_rules` is not needed |
| `ellipse` | `add_ellipse` | gcs stores the major end (`MajorEnd`), not the focus: made from `c_id`, `focus1_id` and `radmin`; `Focus` coincident with `focus1_id` |
| `arc_of_ellipse` (and its rules) | `add_ellipse_arc` | same parameters (from the major axis, counter-clockwise) |
| `hyperbola` | `add_hyperbola_arc` from −1 to 1 | gcs has pieces of a branch; a point on it is not held to the piece (a contact goes on past its ends) |
| `arc_of_hyperbola` (and its rules) | `add_hyperbola_arc` | same parameter: `c + a·cosh t·u + b·sinh t·v` |
| `parabola` | `add_parabola_arc` from −1 to 1 | as the hyperbola |
| `arc_of_parabola` (and its rules) | `add_parabola_arc` | planegcs's parameter `u` (the point `v + u²/4f·x + u·y`) is gcs's `t = u / 2f` |
| `bspline` | `add_spline` | open, equal weights, knots clamped and evenly spread (gcs runs them from 0 to 1); `Control` *k* coincident with `pole_ids[k]`. Other knots or weights: the Rust API's `Spline`; periodic: not yet |

## 3. Constraints

"Checked" says how each was checked against planegcs 1.3.0: **same** (both
give the same answer), **agree** (under-defined: each takes the other's
answer as solved, and both count the same freedoms), **meaning** (planegcs
1.3.0 cannot be run on it, see section 4: gcs's answer checked against what
FreeCAD defines the constraint to mean). Helper geometry the translator adds
is construction geometry, named after the constraint.

| planegcs | gcs | Checked |
|---|---|---|
| `equal` | of two points' `x`: `VerticalPoints`; of `y`: `HorizontalPoints`; of two `radius`: `EqualRadius`; of two `radmin`: `EqualMinorRadius` | same |
| `proportional` | not translated: gcs has `LengthRatio` of two lines' lengths, no ratio of other parameters | — |
| `difference` | of two points' `x`: `DistanceX { p1: second, p2: first }` (planegcs: param2 − param1; gcs: x1 − x2); of `y`: `DistanceY` | same |
| `p2p_distance` | `PointDistance` | same |
| `p2p_angle_incr_angle` | as `p2p_angle`, of `angle + incrAngle` | same |
| `p2p_angle` | `LineAngle` of a line through the two points | same |
| `p2l_distance` | `PointLineDistance`, signed for the side the point is drawn on (gcs's is signed, planegcs's is not) | same |
| `point_on_line_pl` | `PointOnLine` | same |
| `point_on_line_ppp` | `PointOnLine`, of a line through the two | same |
| `point_on_perp_bisector_pl`, `_ppp` | `EqualLength` of the lines from the point to the two ends | same |
| `parallel` | `Parallel` | same |
| `perpendicular_ll` | `Perpendicular` | same |
| `perpendicular_pppp` | `Perpendicular` of lines through the pairs | same |
| `l2l_angle_ll` | `Angle` (from the first to the second, counter-clockwise) | same |
| `l2l_angle_pppp` | `Angle` of lines through the pairs | same |
| `angle_via_point` | `AngleAt` between the curves where they are at the point: an end of a curve where the point is one, any point of a line, else a contact of the curve made coincident with the point (a `point_on_circle` of the same point takes it as its own) | same, agree |
| `angle_via_two_points` | `AngleAt`, at the two points | same |
| `angle_via_point_and_param`, `…_two_params` | `AngleAt`, at the point (the parameters are where gcs's contacts are) | same |
| `midpoint_on_line_ll`, `_pppp` | a point, `Midpoint` of the first line and `PointOnLine` of the second | same |
| `tangent_circumf` | `CircleCircleTangent { external: !internal }`, of the circles (or arcs) whose centres and radii it names | same |
| `tangent_at_bspline_knot` | `TangentAt` of the line and the curve at the knot: at an end knot `SplineStart` / `SplineEnd`, inside a contact held at the knot | agree; meaning at an end |
| `p2p_coincident` | `Coincident` | same |
| `horizontal_l`, `vertical_l` | `Horizontal`, `Vertical` | same |
| `horizontal_pp`, `vertical_pp` | `HorizontalPoints`, `VerticalPoints` | same |
| `coordinate_x`, `coordinate_y` | `DistanceX`, `DistanceY` from a held point at the origin | same |
| `arc_rules` | none needed | same |
| `point_on_circle` | `PointOnCircle` | same |
| `point_on_ellipse`, `point_on_hyperbolic_arc`, `point_on_parabolic_arc` | a contact of the curve, coincident with the point | agree, same |
| `point_on_bspline` | a contact held at `pointparam` (planegcs holds a parameter it is given), coincident with the point | same |
| `arc_of_ellipse_rules`, `arc_of_hyperbola_rules`, `arc_of_parabola_rules` | none needed | agree, same |
| `curve_value` | not translated: a contact of the curve held at the parameter (`Sketch::add_contact`, `fix_entity`) | — |
| `point_on_arc` | `PointOnCircle` of the arc (on its circle, as planegcs's) | same |
| `perpendicular_line2arc` | the line's second point on the arc's start, and `NormalAt` there | agree |
| `perpendicular_arc2line` | the line's first point on the arc's end, and `NormalAt` there | same |
| `perpendicular_circle2arc`, `perpendicular_arc2circle`, `perpendicular_arc2arc` | not translated (FreeCAD's end-to-end forms): `Coincident` of the ends and `NormalAt` | — |
| `tangent_lc`, `tangent_la` | `Tangent` (the circle on the side it is drawn) | same, agree |
| `tangent_le` | a contact of the ellipse on the line (`PointOnLine`), and `TangentAt` there | agree |
| `tangent_cc`, `tangent_aa`, `tangent_ca` | `CircleCircleTangent`, outside or inside as drawn (as planegcs decides it) | same, agree |
| `circle_radius`, `arc_radius` | `Radius` | same |
| `circle_diameter`, `arc_diameter` | `Diameter` | same |
| `equal_length` | `EqualLength` | same |
| `equal_radius_cc`, `_ca`, `_aa` | `EqualRadius` | same |
| `equal_radii_ee`, `equal_radii_ahah` | `EqualMajorRadius` and `EqualMinorRadius` | meaning |
| `equal_focus` | `EqualFocalLength` | meaning |
| `p2p_symmetric_ppl` | `Symmetric` | same |
| `p2p_symmetric_ppp` | `SymmetricPoint` | same |
| `snells_law` | not translated: gcs has no refraction | — |
| `c2cdistance` | `CircleCircleDistance`, outside or inside as drawn | same |
| `c2ldistance` | `CircleLineDistance`, on the side drawn | same |
| `p2cdistance` | `PointCircleDistance`, signed: negative where the point is drawn inside | same |
| `arc_length` | `CurveLength` from `ArcStart` to `ArcEnd` | same |
| `internal_alignment_point2ellipse` | one coordinate of the point that of `MajorEnd`, `MinorEnd`, `Focus`, or of a point opposite one about the centre (`SymmetricPoint`) | agree (type 0), meaning |
| `internal_alignment_ellipse_major_diameter`, `_minor_` | the point nearer the positive end `Coincident` with it (`MajorEnd`, `MinorEnd`), the other `SymmetricPoint` about the centre | agree |
| `internal_alignment_ellipse_focus1` | `Coincident` with `Focus` | agree |
| `internal_alignment_ellipse_focus2` | `SymmetricPoint` of `Focus` about the centre | agree |
| `internal_alignment_point2hyperbola` | as for an ellipse; the minor axis as FreeCAD has it (below) | meaning |
| `internal_alignment_hyperbola_major_diameter` | as for an ellipse | agree |
| `internal_alignment_hyperbola_minor_diameter` | FreeCAD puts a hyperbola's minor axis across its vertex, the minor radius each way; gcs's `MinorEnd` is that far from the centre. Two points made at FreeCAD's ends (by `SymmetricPoint`s of `MajorEnd`, `MinorEnd` and the centre), the points `Coincident` with them | agree |
| `internal_alignment_hyperbola_focus` | `Coincident` with `Focus` | agree |
| `internal_alignment_parabola_focus` | `Coincident` with `Focus` | same |
| `internal_alignment_bspline_control_point` | the circle's centre `Coincident` with `Control` *k*, and its `Radius` the pole's weight | same |
| `internal_alignment_knot_point` | at an end knot, `Coincident` with `SplineStart` / `SplineEnd`; inside, with a contact held at the knot | same |

77 of the 83 are translated, and each is checked; 6 are not (`proportional`,
`curve_value`, three end-to-end perpendiculars, `snells_law`).

## 4. Where they differ

- **Angles hold both ways in gcs.** `LineAngle`, `Angle` and `AngleAt` are
  met at the angle asked and at it plus a half turn, and a solve keeps the
  side the geometry is drawn on (it says `BranchFlip` when it cannot);
  planegcs's angles are exact. A sketch whose angles were measured from its
  geometry (as FreeCAD's are) is drawn on the side meant; one drawn on the
  other side stays there in gcs, until `flip`.
- **Signed distances.** gcs's point-to-line and point-to-circle distances
  are signed, and tangencies and distances between circles say outside or
  inside: the translator reads the side from the drawing, as planegcs decides
  its own when the constraint is made.
- **Freedoms.** planegcs's binding gives every B-spline its ends as four
  numbers of their own, which nothing ties to its poles: it counts four
  degrees of freedom more than gcs for a sketch with one.
- **What planegcs 1.3.0 cannot do,** measured: `equal_radii_ee`,
  `equal_radii_ahah` and `equal_focus` make its WebAssembly trap; it takes
  every `alignmentType` of `internal_alignment_point2ellipse` (and
  `…2hyperbola`) as 0, the major end's x; and `tangent_at_bspline_knot` at an
  end knot fails. gcs does each, checked against FreeCAD's definition.

## 5. Calls

| planegcs (`GcsWrapper`) | gcs |
|---|---|
| `push_primitives_and_params(primitives)` | `fromPlanegcs(primitives).edits`, in an `edit` request |
| `solve(algorithm)` | the `solve` edit. gcs has one method (a trust-region dogleg, a Levenberg–Marquardt retry, and a walk for a large jump); there is nothing to choose |
| `apply_solution()`, then `sketch_index.get_primitives()` | `applySolution(primitives, answer.model)` |
| `set_max_iterations(n)`, `set_convergence_threshold(t)` | the `solve` edit's `options`: `max_iterations` (100), `tolerance` (1e-10) |
| `get_gcs_conflicting_constraints()` | the query `conflicts` (sets of constraints, each with the one to take out), or `status`; names through `idOf` |
| `get_gcs_redundant_constraints()`, `…partially_redundant…` | the query `status` (its constraints `Redundant`, `PartiallyRedundant`) or `diagnose` |
| `has_gcs_conflicting_constraints()` | the query `evaluate` (`conflicting`) |
| `gcs.dof()` | the query `dof` |
| `set_sketch_param(name, value)` | `set_value` of the constraint named as the param |
| a `temporary` constraint and `solve` (planegcs's drag) | the `drag` edit, or the typed `Sketch`'s `beginDrag` / `dragTo` / `endDrag` |
| — | more than planegcs has: `advise` (each problem with its fixes, as edits), `freedoms`, `alternatives`, `derivatives`, `flip`, `would_add`, `auto_dimensions`, priorities and limits of dimensions |

For the loop an editor runs around these calls (undo, ids, what to show of a
diagnosis), see [EMBEDDING.md](EMBEDDING.md).
