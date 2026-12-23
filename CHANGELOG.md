# Changelog

All notable changes to `gcs` are recorded here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/); the versioning
policy is [Semantic Versioning](https://semver.org/) (0.x: breaking changes
are allowed with an entry here).

## Unreleased

### Added

- A drag stops where bodies touch, as a drive does: a `Motion` told to
  (`stop_at_contact`) goes from where the grips are towards the cursors by
  pieces, none of which takes two watched bodies further into each other or
  moves one further than a quarter of the least shape; the piece that would
  is cut down to where they touch, the poses between where it started and
  where it went blended and solved again (a drag frame towards a cursor the
  assembly cannot reach settles only to about 1e-4, so halving the cursor's
  way alone stops that far short). `Motion::touching` names the pairs that
  touch, at any time. By name: `drag` with `contact`, each frame naming what
  touches.
- Parts that are not convex: `Shape::Mesh`, a closed surface of triangles
  (`rigid3d::Mesh::new` checks it is closed, wound alike counter-clockwise
  from outside and encloses a volume, and sorts its triangles into a tree of
  boxes once). Its distance to another shape is that of its nearest
  triangle, exact; whether a point is in it, by a ray's crossings; how far
  two go into each other, the depth of the deepest point found of either in
  the other (the corners where their boxes overlap, the middles of the
  stretches of crossing edges within the other, of a convex shape its centre,
  corners and furthest point behind each triangle it crosses): never more
  than the least way to part them, and that way where the deepest point is
  one of those and the surface over it flat. A drive or a drag stopping at
  contact takes a mesh's thinnest wall as its size. By name: `{"Mesh":
  {"points": …, "triangles": …}}` in `shapes`.
- B-spline and NURBS curves in a 3D sketch: a `SpaceSpline` with a
  `Spline` basis (`SpaceEntity::spline`: knots, degree and weights) is a
  curve of as many pieces as its knots make, rational where it is weighted,
  so a circle is drawn exactly. `SpaceSketch::add_nurbs_spline`, and by
  name `add_spline` with `basis`. `PointOnSpline` takes it as it takes a
  Bézier curve (the nearest point looked for among twenty places in each
  piece); `SplineEndpoint` holds a point where the curve starts or ends,
  which of a spline whose knots do not start (end) at a control point is
  each one's share there. A Bézier curve is evaluated as before, to the
  last bit. Copies keep the knots. The 3D corpus has a `nurbs-curve`
  family: 216 → 228 cases, no flips.

### Changed

- `Spline::defect` is public, as `SurfaceBasis::defect` is: what is wrong
  with a basis over so many control points.

### Upgrading from 0.8

- `SpaceEntity` has a field more, `spline`: a struct literal names it
  (`None` for all but a B-spline curve); `SpaceEntity::new` and the other
  constructors set it.

## 0.8.0 — 2026-12-23

What commercial solvers had and this did not. Joints smooth to the third
order (G3, `Constraint::EqualCurvatureRateAt`); B-spline and NURBS surfaces
in a 3D sketch; interference and clearance of an assembly's convex bodies,
and a drive that stops where they touch; a large component's factorisation
on several threads, the same to the last bit; points put in place by
construction, in closed form, and `Sketch::construction`. Measured against
SolveSpace on the same machine (`tools/vs-solvespace`). The WebAssembly
binding is built for size (3.95 MB).

### Added

- Joints smooth to the third order (G3, C-17): `Constraint::EqualCurvatureRateAt`
  keeps the curvature of two curves changing as fast along either at a point
  of each (`dκ/ds`, which does not depend on which way a curve runs), so with
  `Coincident`, `TangentAt` and `EqualCurvatureAt` a joint has neither a jump
  nor a kink in its curvature. Every curve kind: lines, circles and arcs,
  ellipses, hyperbolas, parabolas, splines (rational ones too), a host's curve
  (its fourth derivative from differences of its third), and offsets, of which
  it is worked out from the curve that is offset (`κ'/(1 − dκ)³`). Its
  derivatives are checked against differences of its residual; two splines
  joined at G3 stay so as a held control point moves (`tests/g3.rs`).
- Points put in place by construction (C-10, C-12). A block of a 2D solve
  that is one point two lines or circles put in place (two distances, a
  distance and a line, a point on a line or a circle, a length and an angle,
  along or across or at an angle to a held line, x or y distances, a
  midpoint, a symmetry) has its roots in closed form: of the points where
  they meet, a solve takes the nearest where the point stands if Newton's
  steps came to another or to none (each root checked against the
  equations). A point drawn on the line through its two centres, where the
  steps have no direction across, is now solved. Where the steps solve it,
  as they did in all of 6768 solves of the 2D corpus from far starts (429 of
  1413 blocks of two unknowns with a closed form, the steps on none of them
  at another root), nothing changes. `Sketch::construction` says how a
  sketch is built, block by block (a `Construction` of `ConstructionStep`s:
  a point and its constraints and roots, an unknown one equation fixes, a
  part solved otherwise): 294 of the 442 cases of the 2D corpus to solve
  are built so, 141 points placed in them.
- Interference and clearance of an assembly's bodies (C-22): a body carries
  convex `rigid3d::Shape`s in its own coordinates (balls, capsules,
  cylinders, boxes, convex hulls; `ConstraintSystem::set_shapes`, scaled with
  the body). `rigid3d::clearance` says how far apart two bodies are, or how far
  they go into each other (the least way to part them), with the points it is
  measured between; `rigid3d::interference` names every two that go into each
  other or come nearer than a gap (boxes along the axes swept first). Distance
  by GJK, a ball and a capsule a point and a segment with a margin; depth by
  the expanding polytope. `Motion::stop_at_contact` stops a drive where
  watched bodies come to touch, as at a limit (no step takes two further into
  each other, none moves a body more than a quarter of the least shape, so
  nothing is passed through), and `DriveFrame::touching` names them; two
  into each other at the start may part, and go no deeper. By name: the edit
  `shapes`, `drive` with `contact`, the queries `interference` and
  `clearance`. Checked against what balls, boxes, capsules and cylinders say
  of themselves, and on random convex hulls against a certificate (each
  point on its hull and a plane between them holding each to its side; the
  depth reached along its own way and along no sampled direction less)
  (`tests/interference.rs`).
- gcs and SolveSpace on the same machine (C-46, its third part):
  `tools/vs-solvespace/compare.py` (outside the workspace and the package;
  SolveSpace is GPL) puts what SolveSpace's library can say of the 2D and 3D
  corpora to `slvs` 3.3 and to gcs, with one judge. Both solve every case that
  is to solve, to the same solutions, and come back from starts drawn off by
  up to 3; SolveSpace calls a coincidence given twice inconsistent, names one
  constraint of a conflict where gcs names a least set, takes 1.85 times as
  long at the median (7730 ms against 21 ms on a grid of 1800 parameters) and
  refuses more than 2048 unknowns (`benches/BASELINE.md`).
- B-spline and NURBS surfaces in a 3D sketch (C-21): a
  `SpaceEntityKind::Surface` with a `SurfaceBasis` (`SpaceEntity::surface`:
  knots and a degree across and along, a weight per control point or none)
  is a surface of as many pieces as its knots make, rational where it is
  weighted, so a piece of a sphere, a cylinder or a torus is drawn exactly
  (`SpaceSketch::add_nurbs_surface`; by name, `add_surface` with `basis`).
  `PointOnSurface` and `PointSurfaceDistance` take it as they take a Bézier
  patch; a Bézier patch is as it was, to the last bit. A surface can be
  copied now (mirrored, moved, turned), its knots and weights with it.
  Checked against the distances a cylinder's and a sphere's own formulas
  give, a Bézier patch written as a B-spline surface, and the derivatives of
  a surface of many rational pieces against differences
  (`tests/nurbs_surfaces.rs`); the 3D corpus has a `nurbs` family (204 → 216
  cases).

### Changed

- A large component's factorisation is shared out among threads (with the
  `rayon` feature; C-09): subtrees of the supernodes' tree side by side, and
  the supernodes above them each with its columns worked out side by side.
  Each supernode, and each column of it, takes from those before it in the
  order it would one after the other, so the factor is the same to the last
  bit whatever the number of threads (tested against the factorisation as it
  was, at 2 to 24 threads). Only above a work of 2e8 (between 12 800 and
  45 000 parameters on a grid held by distances): a factorisation of a few
  milliseconds is cut too fine to gain. A factorisation of 45 000 parameters
  49 ms against 41, of 125 000 618 against 207.
- The WebAssembly binding is built for size (`opt-level = "s"` in the
  profile `wasm`): 3.95 MB instead of 5.23, ten kilobytes from the 5 MiB CI
  holds it to; the same to the last bit, quicker to start, a large solve two
  fifths slower (a grid of 1800 parameters 14.0 ms against 9.9;
  `benches/BASELINE.md`). Native builds are as they were.

### Fixed

- The MCP server over HTTP reads what a call sends before it answers, also
  a call it refuses (another origin, another path, another protocol
  version): a connection closed with the body unread ended in a reset on
  Windows, and the refusal with it (its test failed one run in three or so).

### Upgrading from 0.7

- A new variant, which a `match` without a wildcard names:
  `Constraint::EqualCurvatureRateAt`.
- `rigid3d::DriveFrame` has a field more, `touching`: a struct literal of it
  names it (empty).
- `SpaceEntity` has a field more, `surface`: a struct literal of it names it
  (`None`). A document without it reads as before.

## 0.7.0 — 2026-12-23

Surfaces, splines made over, a ball joint in a cone, batches, and glam 0.34.
A 3D sketch has Bézier surface patches and points held on them (C-21); a
spline takes a knot, is fitted to samples or closed through points (C-17); a
ball joint is kept in a cone (C-20); a sketch's solution has second
derivatives and sensitivities from one factorisation (C-27); batches of
variants are solved side by side (C-32); the MCP server speaks HTTP (C-34);
workplanes and offsets go by name (C-61), and the distance between two lines
is a dimension (C-23). The vectors, matrices and quaternions are glam 0.34's
(#9), for the sibling multibody.

### Added

- Splines made over, fitted and closed (C-17). `Spline::with_knot` inserts
  a knot and `Spline::elevated` raises the degree by one, the curve where it
  was (rational ones too: the new spline's space holds the old curve, and its
  control points are those that pass through it at the Greville abscissae,
  in homogeneous coordinates); `Spline::fitted` fits a spline to samples
  within a tolerance with as few control points as keep to it (least squares
  with the ends held, the knots placed by *The NURBS Book* eq. 9.69, one
  control point more until it keeps to them); `Spline::through_closed` is
  the closed spline through points, the periodic one written as an open one
  over a period, and `Sketch::add_closed_spline_through` puts it in a sketch
  held closed and as smooth where it closes as anywhere (each derivative up to
  the degree's less one the same either side, as a `Centroid` of control
  points, its weights some below nothing): its points held, nothing is free.
  The edit `add_spline_through` takes `closed`.
- Surfaces in 3D (C-21). A Bézier surface patch (`SpaceEntityKind::Surface`,
  `SpaceSketch::add_surface`, the edit `add_surface`): `rows × cols` control
  points, each a point like any other (`SpacePointRef::Control`). A point is
  put on one by `PointOnSurface` (along the normal from the patch's nearest
  point, the patch going on as its polynomials do past its edges), and held
  a signed distance from a plane, a sphere, a cylinder, a cone, a torus or a
  patch by `PointSurfaceDistance` (positive on the side the normal points
  to; a dimension like any other). Their derivatives are the finite
  differences' (`tests/space3d_surfaces.rs`); two families of the 3D corpus
  (a point off a torus, one on a dome; 180 cases to 204) solve, diagnose,
  drag and find alternatives as labelled.
- A ball joint kept in a cone (C-20): `Coordinate::Tilt`, how far the Z axis
  of its second frame is tilted from that of its first, from nothing to a
  half turn; a `Limit` of it keeps the joint in a cone, a `Drive` of it sets
  the tilt (`Joint::has_coordinate` says what a joint's drives and limits can
  be of). Solved, the arm is brought back to the cone; dragged by a
  `Motion`, it follows inside and stops at the edge. A hinge dragged or
  driven past its limit stops at it too (as it did; now tested).
- Second derivatives, and sensitivities from one factorisation (C-27).
  `Sketch::second_derivatives(dimension)`: per parameter, how fast its
  derivative changes with the dimension (`∂²p/∂v²`), from the same
  factorisation as the first derivatives and the second derivative of the
  residuals along the way the solution goes (a step either way along it);
  against the geometry by hand (an arm's tip, a triangle's apex) to 1e-6 and
  against central differences of solves (lengths and an angle) to 1e-4. None
  for a component that is not fully determined. `Sketch::sensitivity_probe()`
  keeps what `sensitivities` works out (the components, the factorisation of
  each one reached) for every driven dimension asked after: a hundred of a
  chain of 706 parameters take 5.5 ms rather than 55.8, the answers the same
  to the last bit. `Sketch::sensitivities` is one probe asked once.
- A gate on time in CI (C-52): `tools/timegate.py` runs the benchmarks of
  `benches/solve.rs` in two checkouts, the commit to compare with and the one
  to check, on the same machine in turns (three rounds, the first of each
  the other one than the round before), takes each at its fastest and fails
  when one is more than 1.3 times as slow; its table goes to the job's
  summary. The job `timegate` compares a pull request with its base and a
  push with the commit before. Beside the gate on iterations
  (`tests/work.rs`), which a slower iteration passes.
- The MCP server over HTTP (C-34): `gcs-mcp --http` (`--host`, `--port`,
  `--path`; 127.0.0.1:8000, `/mcp`) speaks the protocol's streamable HTTP with
  nothing but Python's own library: a message POSTed, a request answered with
  JSON (or one event to a client that takes only an event stream), a
  notification with 202; a session for each client that initializes (its
  `Mcp-Session-Id` on every call after, ended by DELETE), each with models of
  its own; a call from a page of another origin, of an unknown protocol
  version, or of a session that is not, refused; GET is 405 (the server has no
  stream of its own). Every tool's test runs over both standard input and
  output and HTTP (`gcs.mcp.HttpServer`).
- More that inference reads (C-33). A spline's control points are points
  like any other (joined to a line's end, on a line, also where it goes on: a
  spline leaving it the way it runs), and the first and last legs of its
  control polygon level or upright; a circle touching a line where the line
  goes on, as far again as it is long; two points of two like entities of one
  size mirrored in a construction line (`Symmetric`); and a tolerance in the
  sketch's own units, `Tolerances::screen` (a pixel of the view the drawing
  was made in), in place of a share of what is related. Each comes back as the
  corpus's relations do (`tests/infer_kinds.rs`: symmetry 180/180 exactly and
  roughened by a thousandth of each entity, a circle beyond a line's end
  60/60, a spline 180/180 and 179/180; small squares of a large drawing 192
  of 200 by a pixel, 148 by a share); the corpus gives back 22753 of 22774
  (22739) exactly and 22183 (97.4%) roughened.
- Workplanes by name, and outlines offset by name (C-61). A workplane has a
  name (`SpaceSketch::set_workplane_name`, `workplane_named`; the edits
  `add_workplane` with a `name` and `name_workplane`), written with the model
  and read back, no two alike; wherever a request takes a workplane (the
  edits `workplane` and `free_workplane`, a point `{"OnWorkplane":
  {"workplane": "deck", …}}`, a constraint of a workplane's sketch) its name
  will do, and every answer calls it by its name. The 2D edit `add_offset`
  draws an outline again at a distance with its corners, as
  `Sketch::add_offset` does (the distance a number or an expression of
  variables by name), and names each piece and its constraint;
  `gcs_host::Sketch::add_offset` checks it first. The typed `SpaceSketch` of
  Python and WebAssembly names its workplanes too.
- The distance between two lines (C-23): `Constraint::line_distance(of, is,
  distance)`, the second line parallel to the first and that far to its left
  (negative: to its right), the ends of both free. It is the `Offset` of two
  lines with neither end across, which is what a line–line dimension is, so
  no new kind: measured, set, soft, flipped by its sign, in the protocol by
  name, `{"Offset": {"of": "base", "is": "rail", "distance": 3}}`. A family
  of the 2D corpus (a ladder, a tilted rectangle, a redundancy and a
  conflict; 558 cases to 564) solves and diagnoses as labelled.
- Typed 3D sketches and assemblies in the bindings (C-40). Python and
  WebAssembly have, beside `Sketch`, a `SpaceSketch`: a 3D sketch with its
  workplanes, its points, lines, planes, spheres, cylinders, cones, tori,
  circles, arcs, splines and variables added a call at a time, constrained,
  solved, diagnosed, flipped and dragged (`begin_drag`, `drag_to`,
  `end_drag`), a point of a workplane's sketch read where it is in space. And
  an `Assembly`: bodies added, placed, scaled, grounded and constrained,
  solved and diagnosed, and moved the way it is put together by a `Motion`
  (`begin_motion`, then frame after frame `drive_to`, by drives, and
  `drag_to`, by points of bodies), the bodies and the driven values following;
  a change to the assembly by anything else ends a motion, and a frame asked
  of it then is refused. Every class also takes one edit or one query of a
  request at a time (`edit`, `query`), by name or number: what it has no call
  for (a 2D spline through points, an offset, a copy, a rigid group, an
  expression, inference, advice, a sub-assembly, …), an edit that cannot be
  made making nothing. They are `gcs_host::SpaceSketch` and
  `gcs_host::Assembly`, every call checked first as `gcs_host::Sketch`'s are,
  and the requests of the families `space` and `assembly` make their edits
  through them: built call by call, a 3D sketch and an assembly are the
  documents the requests that build them make, byte for byte
  (`bindings/host/tests/typed.rs`). The WebAssembly module is 5.0 MB (1.5
  gzipped), from 4.7 (1.4).
- A guide to embedding gcs in an editor, and a way over from planegcs
  (C-41). `docs/EMBEDDING.md`: what a host keeps and what gcs keeps, what to
  call and show after each action, conflicts and their fixes, dimensions,
  drags, undo, deletion and `compact`, saving, time and threads, the same by
  requests; `examples/editor.rs` is its loop as a program, and `cargo test`
  runs it. `docs/FROM_PLANEGCS.md` maps the primitives and the 83 constraints
  of planegcs (FreeCAD's solver; its npm build `@salusoft89/planegcs`) to gcs,
  and `bindings/wasm/planegcs.mjs` is the map as a translator: planegcs's JSON
  in, the edits of a gcs request out (its ids the names), and an answer back
  as planegcs primitives. 77 of the 83 are translated. 74 small sketches, run
  through both by `tools/vs-planegcs/migration.mjs`, come out the same (52) or
  each takes the other's answer with the same freedoms (16); 6 planegcs 1.3.0
  cannot run (three trap its WebAssembly, it reads every alignment type as the
  first, a tangency at an end knot fails) meet FreeCAD's definitions.
  `bindings/wasm/planegcs_check.mjs` holds the binding to planegcs's answers
  without planegcs, in CI.
- Batches and rewards (C-32). `SpaceSketch::solve_variants` (dimensions by
  the numbering of the reports, a workplane's too) and
  `rigid3d::assembly_solve_variants` solve a batch of dimension and drive values
  on copies, side by side with `rayon`, as `Sketch::solve_variants` does a 2D
  sketch's. The protocol has, in every family, the query `evaluate` — what
  `interchange::evaluate` says of the model: converged, the freedoms left,
  redundant, conflicting, fully defined, and of a 2D sketch how like a
  `reference` it is by the names they share — and the query `variants`, each a
  list of `{"constraint": …, "value": …}` solved on a copy, with where
  everything is if asked (`geometry`), at most 1000 at a time.
  `cargo xtask corpus throughput` measures both on a corpus, on one thread.
- The C ABI says its version (C-40): `gcs_version()`, as `GCS_VERSION` in
  `gcs.h` is written, so that a host sees that it is linked to another library
  than its header's.
- Property tests of every kind (C-49). `tests/properties.rs` draws 2D sketches
  with arcs, ellipses and splines, limits, soft constraints and expressions of
  variables, and 3D sketches with an arc, a spline, limits, soft constraints and
  expressions: what converges meets every constraint of a level it says it met,
  a limit by being within it and a dimension an expression gives by measuring
  what that comes to, and stays where it is when solved again. Seeds 1 to 12
  pass at twenty times the cases; the four faults below were found so.
- The 3D corpus has cylinders, cones, tori, splines and workplanes that move
  (C-50): 180 cases in fifteen families, gated as the ten before were, and
  every case left free dragged out and back by a point of it (33 cases, 792
  frames: every one converges, none turns over, each is back within 2.2e-9).
- Branch stability as a number (C-51). Each corpus has `branch_stability`:
  every dimension of a case its dimensions determine jumped to ten times and to
  a tenth of its value and back, every such case moved far by its holds, and
  every case left free dragged out and back, counting the trips that turn over,
  those that say so (`BranchFlip`) and those that do not. `cargo test --release
  --test corpus --test space3d_corpus --test assembly_corpus branch_stability
  -- --nocapture` reports the three families; the counts are gated exactly, and
  written in `benches/BASELINE.md` and the README.
- `SpaceSketch::all_params` and `set_all_params`: the parameters of a 3D sketch
  and of each workplane's in turn, as `derivatives`, `alternatives` and
  `solve_variants` number theirs, so that an alternative of a sketch with
  workplanes can be put in place.
- Fuzz targets (C-48), in a workspace of their own (`fuzz/`, cargo-fuzz on
  the nightly toolchain): a request of each family to `gcs_host::request`, and
  a document read by `gcs::interchange` (and written and read again, the same).
  Their seeds are kept (`fuzz/seeds/`: the requests the protocol's tests make,
  small documents of the three corpora), and `cargo test -p gcs-host --test
  fuzz_corpus` runs them on the stable toolchain in every test run; CI fuzzes
  each target a minute.
- `SpaceConstraint::AxisAngle` (C-75): the angle between the axis of a
  cylinder, a cone or a torus and a direction, the dimension that turns such a
  shape; and `SpacePointRef::Control { spline, index }`, a control point of a 3D
  spline as a point like any other. `SpaceSketch::auto_dimensions` offers the
  angles of the axes, the distances of control points and of the points of a
  workplane that moves (what turns it): the advice now defines every case of the
  3D corpus left free.

### Upgrading from 0.6

- New variants, which a `match` without a wildcard names:
  `SpaceEntityKind::Surface`, `SpacePointRef::Control`,
  `SpaceConstraint::{AxisAngle, PointOnSurface, PointSurfaceDistance}` and
  `rigid3d::Coordinate::Tilt`.
- **glam 0.34** (from 0.29), still with `libm`: the vectors, matrices and
  quaternions in the API are glam 0.34's, so a crate that passes them in
  or reads them out moves to glam 0.34 with this release. Every result is
  unchanged, the corpora to the last bit. (glam 0.34 needs Rust 1.85; this
  crate's minimum stays 1.88.)
- `cargo xtask corpus report` counts a solve from a start drawn off that
  did not come back apart where it stopped at a line, circle or arc no
  longer than the start is off (what the start turned over, not a crawl),
  and `XTASK_DETAIL` prints the three constraints least met there (C-72:
  of 52 sketches that ran out of iterations from 0.01 off, 36).
- `Offset`'s `opposite` may be left out when a constraint is read (both
  ends free); the schemas say so.
- A 3D plane, cylinder, cone or torus along no direction (a normal or an axis
  of zeros) is refused, by a request and by a typed call, as a workplane's
  normal was. `rigid3d::DriveFrame` is written and read under `serde`.
- The functions of `f64` that a platform's C library rounds its own way —
  sines and cosines and their inverses, exponentials, logarithms, powers, the
  hypotenuse — are the `libm` crate's, and glam is built with its `libm`
  feature (C-39): a solve comes out the same to the last bit on every
  platform, a WebAssembly build's included. `bindings/wasm/agreement.mjs`
  solves 67 documents of the 2D corpus in the WebAssembly binding and
  compares every number with what a native build wrote (`agreement.json`):
  all agree (62 did, with the platforms' own sines). The corpus solves as fast.
- The WebAssembly binding is built with the profile `wasm` (link-time
  optimisation, one codegen unit) and `wasm-bindgen --remove-name-section`:
  4.7 MB (1.4 gzipped) where `release` made 6.8 (1.6), its solves a little
  faster. CI writes the size in the job's summary and fails past 5 MiB.
- A large jump of a dimension (to more than three times its value or less than
  a third, or the other sign) whose solve arrives moving something against, or
  far from, where the dimension's derivatives take it is walked as well, and
  the walk's configuration kept where it is the nearer to them (C-77): a row of
  circles held level and tangent, a radius made ten times as large, keeps the
  next circle on its far side. No one constraint of it changes side, so
  nothing said it before. A jump that does not turn back is solved as before,
  to the last bit; one that is checked costs the derivatives once.
- An assembly's solve from poses (`ConstraintSolver::solve_from`) moves each
  part whose holds have all been moved by one amount with them first, as a
  sketch does, and walks a large jump of a distance, an angle or a mate's gap
  or angle as a sketch walks a dimension (C-78): a screw moved far comes round
  no turns off, and a link held at a right angle, made a tenth of it and back,
  comes back as it was. (A drive is taken by `Motion::drive_to`.) In the branch
  stability of the corpus, silent flips: 2D 18 → 0, assemblies 40 → 9.

### Fixed

- A drag of a 3D sketch handed a control point that its spline does not
  have panicked (an index past the parameters); it now drags nothing, as for
  any point that is not there. Found by `tests/invalid.rs` once the schema it
  draws from grew (C-21).
- `Sketch::advise` offers a value that mends a conflict for a dimension of
  more than one equation too (the distance between two lines): where what
  it measures without it mends nothing (the second line could tilt), its
  value is let go, the lines kept parallel, and the value the solve finds is
  offered.
- What is drawn on a workplane that moves is under-defined where the plane can
  take it (C-76): the status and the freedoms of an entity of its sketch now
  count the motions of the frame that move a point of it, or turn what is
  curved, not only its own on the plane.
- `Sketch::constraint_value` and `SpaceSketch::constraint_value` of a
  dimension whose value is an expression took a variable at the value a soft
  `VariableValue` gives it, met or not; a dimension whose variable was wished
  to be −4 read −1 while the geometry measured 0. They now take the values that
  constraints of priority 0 give, and the other variables as the solve left
  them.
- A solve retried with the sizes of what collapsed held could say `Converged`
  with its residual above the tolerance: it had met the tolerance with the
  holds counted among its equations. The retry now ends with a solve without
  them, a step or two.
- A point held on a 3D spline whose nearest point is an end of it was held to
  a point within where the distance is level: from the end, the Newton steps
  ran to the bottom of a trough, which is the farthest point there when seen
  from beyond its centre of curvature, and the Jacobian, which takes the
  point found to be the nearest, disagreed with the residual. The nearest point
  is now the nearer of the ends and of the nearest points between two samples
  where the distance stops falling and starts to rise.
- In a debug build, the cross-check of the analytic Jacobian against
  differences panicked on entries that are right: at a line of no length, at
  the centre of a circle a billionth off its tangent (a corner nearer than the
  steps), and a million units out, where a centre is added and taken away and
  rounds at its whole size. A wrong entry is still caught (tests of the check).

## 0.6.0 — 2026-12-21

Planes that move and drags across them; bodies at a scale. A workplane of a 3D
sketch can be let move, found by the solve as the 3D constraints on its points
have it, and a 3D sketch with workplanes is dragged as one, a point of a plane
a handle. A body of an assembly is put in at a scale, what is drawn on it as
large as it is (issue #7), and a tangent mate is named so (issue #8).

### Upgrading from 0.5

- `SpaceEntityKind` has the variant `Frame`, which a `match` without a
  wildcard names.
- `Workplane::origin`, `axes` and `to_space` of a plane that moves say where it
  was when it was let move; `SpaceSketch::workplane_pose` says where it is.
- A drag of a 3D sketch with workplanes moves it; its frames stalled before.

### Added

- A workplane that moves (C-15): `SpaceSketch::free_workplane` makes where a
  plane is, its origin and how it is turned, an entity of the 3D sketch
  (`SpaceEntityKind::Frame`: `x y z` of the origin, then the rotation vector
  that takes the plane's axes from where they were), six unknowns a solve finds
  with the rest as the 3D constraints on the points of its sketch have it. The
  frame's point (`SpacePointRef::Point(frame)`) is the plane's origin, and
  `fix_entity` holds it. `SpaceSketch::workplane_pose` (a `WorkplanePose`:
  `origin`, `axes`, `normal()`, `to_space`) says where a plane is now,
  `place_workplane` puts one that moves and `Workplane::frame` names its frame.
  Removing the frame holds the plane where it stands; a compact renumbers it,
  files keep it, and the freedoms of a plane's sketch are said where the plane
  is now. The frame is numbered with the 3D entities, so the reports number as
  before: the 3D sketch's, then each plane's in turn.
- A 3D sketch with workplanes is dragged (C-15): a handle may be a point of a
  plane (`SpacePointRef::on`); the 3D sketch and its planes are dragged as one,
  the 3D constraints on a plane's points followed, the weak dimensions of
  either let go (and keeping what the drag made of them at its end), a plane
  that moves carried. Such a drag does not stop at limits yet: the solve at its
  end meets them.
- Protocol: the 3D edit `free_workplane` (answers with the frame, named if
  asked); `drag` takes handles `{"OnWorkplane": …}` and sketches with
  workplanes; `describe` gives a workplane where it is now, and its `frame`.
- A body of an assembly put in larger or smaller than it is drawn (issue #7):
  `ConstraintSystem::set_component_scale` / `component_scale`. What the
  constraints on it draw in its coordinates (points, the origins of frames,
  faces and their radii, the curves of cams and paths, the roller of a cam) and
  the grips of a drag on it go `scale` times as far out; directions, angles,
  dimensions, gaps, drives, the pose a `Fixed` holds and a `Lock` stay as they
  are. Every solve, diagnosis, drag, measure and derivative reads it; a
  compact, a file and a sub-assembly keep it. `Face::scaled` and
  `Frame::scaled` give the same by hand. Protocol: `add_body` takes a `scale`,
  the edit `scale` sets one, and `describe` gives a body's when it is not 1.
- `Constraint::tangent` (issue #8): a face tangent to another, a mate that has
  them `Touch` with no gap, the radii those of the faces: a cylinder on a plane
  has its axis its radius from it, a sphere its centre, two cylinders side by
  side their axes the sum of their radii apart.

## 0.5.0 — 2026-12-21

Measured on models people made, and more to draw and assemble. `cargo xtask
corpus` reads AutoMate's assemblies, SketchGraphs' and FreeCAD's sketches and
SolveSpace's test models, and a sample of FreeCAD's is a test; what they showed
is mended in the solve (what collapses is solved again, a small drawing is solved
as one a unit across, an arc's end is weighed by the arc it sweeps, redundant
mates that disagree a little are met, a dogleg that runs out goes on by damped
steps) and in the sparse factor. A curve has handles its derivative follows; a
host gives curves of its own, construction and external geometry are marked, and
two curves cross where asked. A 3D sketch is dragged and has priorities, limits,
variables and copies; an assembly has rigid groups and sub-assemblies, cams,
paths and couplings, and offers the dimensions that would define it.

### Upgrading from 0.4

- Enums have more variants, which a `match` without a wildcard names:
  `SolveStatus::ConvergedRedundant` (it counts as converged);
  `EntityKind::HostCurve`; the assembly's `ConstraintKind::Coupling`, `Cam`
  and `Path` (and `ConstraintType`), `Relation::Across`, and
  `AssemblyError::NoSuchProfile`, `NegativeRadius` and `OriginHeldInGroup`.
- Structs have more fields, which a struct literal names:
  `Constraint::PointCircleDistance` and `CircleLineDistance` have `far`,
  `CircleCircleDistance` has `far1` and `far2` (all `false` as before), and
  `Entity` has `host`, `construction` and `external` (`Entity::new` sets
  them).
- `add_constraint` and `replace_constraint` of every family panic, saying
  what is wrong, on a constraint that does not fit the model;
  `try_add_constraint` and `try_replace_constraint` return it instead.
  `fix_param` and `fix_entity` return whether they held anything. Every
  assembly call given poses panics unless there is a pose for each component
  slot.
- `SpaceConstraint::equation_count` takes the entities, as
  `Constraint::equation_count` does.
- A drag of a point that is worked out rather than stored, an arc's end,
  drags what it is worked out from in every build; `begin_drag` and
  `auto_dimensions` panic on a point that is not one of the sketch, or that is
  on a curve of the host's.
- Solves from far off can come out elsewhere than in 0.4: an arc's end is
  weighed by the length of arc it sweeps, collapses are solved again, and a
  dogleg that runs out of iterations goes on by damped steps (see Fixed).

### Fixed

- A 2D solve weighs a turn of an arc's end as the length of arc it sweeps,
  whatever the size of the arc and of the drawing (C-74). It weighed it as
  a length of the drawing's size below a unit (C-71), and as a length of
  one above: a turn of the ends of an arc much smaller than the drawing was
  dear, and of the steps that meet the equations the shortest shrank the
  arc rather than turn its ends. A slot drawn in metres, two half circles
  of 9 mm and two lines tangent to them with nothing dimensioned, had both
  radii taken to nothing from every one of 32 starts off by half its radius
  (in millimetres from none); it keeps them now (`tests/degenerate.rs`). Of
  SketchGraphs' sketches met as stored with no conflict, 344 do not solve
  again from 0.01 off (715) and 4 471 from 0.1 off (4 985); in 9 of the
  344 an arc or a line longer than the start is off collapses (240). Of the
  FreeCAD parts library's, 5 / 44 (4 / 44), the one more running out of
  iterations within 1e-9 of its size. A contact's place and an offset's
  ends are weighed as before. Two tests of far starts name the ones that
  fail now, and a test of offsets at a size of 1e4 takes a solve that ends
  at the precision of its numbers as converged.
- `Sketch::drift_free_params(amp, seed)` draws an arc's ends off along the
  arc by up to `amp`, as it does a contact and the ends of an offset (C-73).
  It turned them by up to `amp` radians, where every length moves by up to
  `amp` in the drawing's unit: an arc of a drawing in millimetres was turned
  a thousand times as far as the same arc in metres, by up to three radians
  in a drawing 300 mm across drawn off by a hundredth. The same holds of the
  ends of arcs of ellipses, hyperbolas and parabolas, and of the sketches of
  a 3D sketch's workplanes, which drifted without even the contacts slid.
  Measured by `cargo xtask corpus report`, which draws a sketch off by a
  share of its size so: of the FreeCAD parts library's sketches (in
  millimetres) met as stored with no conflict, 4 / 44 do not solve again
  from 0.01 / 0.1 off (7 / 166); of SketchGraphs' (in metres, whose arcs
  were hardly drawn off before), 715 / 4 985 (298 / 3 649), most of the
  more an arc longer than the start is off that collapses (C-74). The
  conflict check of the diagnosis, which nudges a drawing by a share of its
  size, nudges arcs so too. Two tests of far starts that restarts and damped
  steps solve name other starts now.
- A 2D solve that fails after taking a line or a circle to nothing has
  what collapsed solved again whatever `SolveOptions::on_failure` says,
  and says it converged when that meets every constraint. What collapsed
  is solved again from where it started, held at the size it had there if
  it collapses again (C-67); but a failed solve that put its components
  back where they started (`FailurePolicy::Restore`, the default) had
  nothing collapsed left to see, so only one that kept what it came to
  (`KeepLast`) tried, and when that met everything the solve still said
  the first one had stalled. Now the solve notes where each component it
  puts back had come to, what collapsed there is solved again, and the
  whole is then judged as a solve of no iterations judges it. Of
  SketchGraphs' sketches met as stored with no conflict, 296 do not solve
  again from 0.01 off (311) and 94 more solve from 0.1 off; the
  converged ones mostly say `BranchFlip`, a short piece the start had
  pointing the other way turned back (C-69).
- A 2D drawing smaller than a unit is solved as it is when drawn a unit
  across. A step went along the parameter of a curve (the angle of an arc's
  end, a contact's place) in its own unit and along every other in lengths,
  so a small drawing weighed a turn of an arc's end as much as a length
  many times its size: the steps along a turn came out too short, and the
  trust radius, cut back once, stayed too small for them. A D of a half arc
  and two lines as far apart as it is across, 0.0375 m wide, ran out of
  iterations from 176 of 300 starts 0.01 off and 286 of 300 starts 0.1 off,
  where one ten times as large solved from all; it solves from all now.
  Below a unit those parameters are taken in units of the component's size
  (as its equations are), and how far one may turn in a step with them;
  a drawing a unit across or larger is solved as before. Of SketchGraphs'
  sketches (in metres) met as stored with no conflict, 310 do not solve
  again from 0.01 off (326) and 130 more solve from 0.1 off (C-71).
- A model whose redundant constraints disagree a little is solved, and says
  so: `SolveStatus::ConvergedRedundant`, which counts as converged. A model
  saved by another system has its numbers to that system's precision, and
  there two shafts in one bore, or a part locked to one that two hinges
  place, agree to a few billionths of their size; no geometry meets them to
  1e-10, and the solve stalled and put the parts back, while the diagnosis
  read them as no conflict. Now a solve that comes to rest where no step
  lowers the residual, with every equation within the diagnosis's bound for
  no conflict in its unit (`PARTIAL_TOL`, 1e-6; `CONSIST_TOL` where nothing
  can move), ends there with that status. The precision of the numbers far
  from the origin excuses none of it. A block of a component, or the
  component over its alias classes, that comes to rest so is solved again
  whole and the nearer rest kept (blocks rest short of a constraint that
  others allow only at an extreme); an assembly's motion still takes the
  least disagreement as a step past a limit. Of AutoMate's assemblies met as
  stored with no conflict, 332 did not solve again from 0.01 off and 6 do
  not now (4 have a part kilometres away, so the size of the assembly is its
  alone and the start puts the rest kilometres off); of SketchGraphs'
  sketches, 383 and 326 (C-64).
- A large solve whose unknowns are far apart in size steps as a small one
  does. The step of a component of 64 unknowns or more comes from conjugate
  gradients with a sparse factor of `JᵀJ` plus a ridge of 1e-10 of its
  largest entry, and the squares of the columns of one of AutoMate's
  assemblies span thirteen decades (the turns of its bodies go with how far
  their mates are): the ridge left most of the small columns out, the steps
  fell short, a solve went down a few times over each step instead of
  squaring what was left, and where the conjugate gradients ran out, a dense
  factorisation of 17 s to 76 s was taken. The ridge is now at most a
  hundredth of the smallest column, down to 1e-14 of the largest (well-scaled
  systems keep 1e-10, and the same steps); and past 1 000 unknowns a step is
  never taken by the dense factorisations: where the conjugate gradients run
  out, the step is where they got to. An assembly of 1 297 bodies from a
  start a hundredth of its size off solves in 87 ms, where ten minutes did
  not; of AutoMate's, solves given 10 s called off from 0.01 off and 0.1 off
  went from 115 and 135 to 1 and 0, and 332 met as stored do not solve
  again (359); of SketchGraphs', from 32 and 95 to 15 and 27, and 383 do not
  solve again (399) (C-70).
- A solve given a time (`SolveOptions::stop`, `PoseSolveOptions::stop`, or
  `Stop::during` over it) ends within the step it is in. The stop was looked
  at between steps only, and a step of a large system can be long: where the
  conjugate gradients do not get there, the dense factorisations take it,
  76 s once on a sketch of 1 028 entities and 17 s on an assembly of 1 297
  bodies. They look at it every column now, the conjugate gradients every
  step, and are not begun once it has come. On AutoMate's and SketchGraphs'
  models, solves given 10 s took up to 115 s and 204 s; now 10.2 s and
  10.4 s (C-65).
- A diagnosis is stopped by `Stop::during` as it goes (as it eliminates,
  relates and checks its rows), where it went to its end: 375 s on an
  assembly given 10 s, now 10.1 s. And one of a large model with many rows
  that depend on others is much faster: what each such row is of the rest is
  worked out over the rows that matter, not all of them (the same, to the
  bit), and one assembly of 2 496 bodies, with 91 500 such rows of 106 469,
  is diagnosed in 1.25 s, where it took 46.7 s (C-65).
- A 2D solve that collapsed geometry, and was made again by damped steps
  (below), collapsed it again where the collapse came from solving block by
  block: a relation the others imply only by their numbers leaves a freedom
  the layout of the blocks does not see, and a later block can then have no
  root but one of no size. A half disc with a radius line to the top of its
  arc (the line's end on the circle, and where the arc ends as well) had its
  radius taken to nothing from any start a hundredth of its size off. The
  solve made again now takes the collapsed components whole. If that
  collapses geometry too, it is made once more with what collapsed held at
  the length or radius it started with: a free side of a small rectangle,
  from a start off by more than it is long, is then a side of that length,
  where the solve was refused; a size the rest decides is not held so, and
  the failure stands. Of SketchGraphs' 361 537 sketches met as stored, those
  that do not solve again from 0.01 of their size off went from 910 to 400,
  and from 0.1 off from 5 189 to 3 967 (C-67).
- A 2D solve whose first step met a redundant relation by collapsing the
  geometry is made again, for the components that collapsed, by damped
  steps from where they started. A centre-point rectangle as Onshape draws
  one (its opposite corners symmetric about the centre, and its opposite
  sides parallel as well, which the symmetry already makes them) was taken
  to its centre by the first Gauss–Newton step from any start a hundredth of
  its size off; the collapse was refused, so the solve said `Stalled` every
  time. It solves now in five iterations. Found in SketchGraphs' sketches
  (C-66); a 3D rectangle drawn the same way did not collapse.
- A constraint that refers to what is not there no longer gets into a model
  through its methods, nor makes a later solve or query panic. Added to a
  sketch of any family with `add_constraint`, one naming an entity, a body or
  a joint that is not there, was removed or is of another kind, or with a
  value that is not finite, used to be taken in silently: half to seven
  tenths of the queries asked of the model after it then panicked (measured
  on constraints of the three corpora with their references drawn at random).
  Such a constraint is refused where it is added now (see Changed). And the
  calls that have a way to say no say it to an id, an index or a point that
  is not there, where they panicked: `remove_constraint`,
  `set_constraint_enabled`, `constraint_value`, `set_constraint_value`,
  `measure`, `flip`, `flip_all`, `solve_near`, `flip_turn`,
  `is_contact_between_ends`, `unfix_entity`, `unfix_param`,
  `is_param_fixed`, `remove_entity`, `remove_workplane_entity`,
  `remove_component`, `is_active`, `bodies_of`, `measure_constraint` and
  `sensitivities` of one that does not fit, a localized solve of components
  that are not there. A value that is not finite is refused by
  `set_constraint_value` (`false`), and an expression of what is no variable
  by `set_constraint_expression`.
- `SpaceSketch::compact` ends a drag that is running, as a 2D sketch's does:
  its handles were numbered as they were before. And `SpaceSketch::conflicts`
  of a sketch with workplanes looks for what conflicts among the constraints
  with the limits of the workplanes' sketches joined to what they are between,
  as a 2D sketch's does, so that a limit can be named.
- An assembly's `validate` named a symmetric mate of two faces of one body
  in a plane of another (`SameComponent`), which its docs give as the way to
  centre a body on a plane; only one of a body with itself all three ways
  is named now.
- What the library makes of what the geometry measures is checked before it
  goes in: a flip whose stand-in or helper constraint would be no number is
  refused (`None`), inference proposes nothing such, and
  `Spline::through_handled` (so `add_spline_handles`, and the host's check
  before it) refuses points so far apart, for how near together two are,
  that a handle's length is no number. `add_offset` panics on a distance of
  what is no variable, which it dropped silently.
- Dragging a 3D sketch with workplanes, where a 3D constraint is on a point
  of a workplane, panicked: the drag, which a sketch with workplanes does not
  take yet, read that constraint without its workplane.
- Dragging an assembly with a mate that holds within a range (`TouchWithin`,
  `AngleWithin`) could panic: what was worked out for the mate without its
  range was taken for it with the range, which has a row more.
- Driving an assembly further than it can go in a while did not come back:
  a motor told to go from 10¹² radians to 0.5 went every step of the way. A
  drive stops after 4096 steps (a motor 256 turns round), not there yet; a
  host that wants more calls again. It stops too when it is told to
  (`Stop`), `Interrupted`.

- Advice took out a constraint that is dependent only where the geometry
  stands: a point on a circle at the one place where a dimension across from
  the centre meets it, a point on a floor and on a ball that touches it.
  Taken out, the geometry anywhere else lacks it. A constraint `status()`
  calls `Singular` is not advised out now, in 2D, in 3D and in assemblies;
  what repeats another still is.
- A drawing drawn roughly and then moved far by its holds came out with sides
  no constraint holds mirrored (a triangle's apex below its base rather than
  above, a 3D point 12 below another rather than above): it was solved from
  where it had been, and only a solved drawing was moved with its holds. A
  component whose holds have all moved alike, by more than ten times as much
  as it is off its other constraints, is moved with them first now, 2D and
  3D, and solved from there; if that does not arrive, from where it was. Moved
  1000 off, every case of the 2D and the 3D corpus that is moved with its holds
  comes out where its solution moved with them does (19 of 463 in 2D and 6 of
  39 in 3D did not); four whose holds do not agree as drawn are solved from
  where they are, and say they turned (`BranchFlip`).
- A solve given a time in the WebAssembly binding (a `solve` edit with
  `seconds`, in any family) panicked: the standard library has no clock on
  `wasm32-unknown-unknown`, and the module had to be loaded again. The
  binding gives the solver JavaScript's clock (`performance.now()`), and the
  time is kept: time enough and it is solved, none and it ends `Interrupted`.
- The crate's tests build without its features: one of the names tests
  wrote a model out through `interchange`, which needs `serde`, and is now
  run only with it. CI tests the crate alone too, where no other member of
  the workspace turns its features on.

### Changed

- `cargo xtask corpus report` judges a sketch as stored by the residual of
  its equations where it is. It took the residual of a solve of no
  iterations, which sets first what one equation alone fixes, and so read a
  sketch whose circle is drawn at 20 and dimensioned 22.5 as met. And a
  sketch with nothing left free comes back if it goes where a solve from as
  stored goes, each angle once round, not to the very numbers stored: an
  arc's end a turn on, and geometry within FreeCAD's tolerance of the
  solution, counted as somewhere else. Of SketchGraphs' sketches, 362 407
  are met as stored with no conflict (362 749), 298 / 3 649 of them do not
  solve again from 0.01 / 0.1 off (290 / 3 645: eight were read as not met,
  redundant dimensions that disagree a little), and 253 111 of the 254 441
  with nothing left free come back from 0.01 off (252 508) (C-47).
- `PointCircleDistance`, `CircleLineDistance` and `CircleCircleDistance`
  have fields more (`far`; `far1`, `far2`; see Added): a struct literal of
  one names them. `cargo xtask corpus` counts an Onshape conic as gcs's
  spline of degree two whose middle weight is `rho / (1 − rho)` (a test
  shows it is the same curve): a point or a tangent on one, its length and
  its `rho` (a weight, which a solve does not change) are in gcs's
  vocabulary, though conics are not converted yet (no spline is). Of
  SketchGraphs' constraints, gcs's vocabulary has 99.56% (99.47%); without
  text and images, and references to nothing, 99.96% (99.86%) (C-68).
- `cargo xtask corpus` writes an Onshape distance of nothing between two
  points (or from a point to a circle's centre) as `Coincident`, which is
  what it says. As a `PointDistance` of 0 it is one equation whose gap has
  no slope where it closes: it takes two freedoms with one equation, and a
  solve comes to it slowly; the documentation of `PointDistance` now says
  so. Of SketchGraphs' sketches met as stored with no conflict, those that
  ran out of iterations from 0.01 / 0.1 off went from 38 / 273 to 29 / 258,
  and 287 do not solve again from 0.01 off (296) (C-72).
- `SolveStatus` has one more variant, `ConvergedRedundant` (see Fixed):
  matching it exhaustively has one more arm. It sits between
  `ConvergedToPrecision` and `BranchFlip`, and `converged` is `true` with
  it.
- `Sketch::alternatives` offers no solution that reaches a thousand times as
  far out as the sketch, its points on curves included: a solve that gets
  there has run off along a curve with no end towards where it meets another
  only at infinity (a line parallel to an asymptote of a hyperbola touches it
  there), and stopped where the numbers ran out, converged to precision with
  its contact at a parameter of 33. Nothing the corpus offered before is
  left out.
- **A large component's sparse factor is ordered on the quotient graph
  where much fills in, and factored by supernodes.** The minimum-degree
  order is still found by joining the neighbours of each eliminated column
  edge by edge while that costs little (at most eight entries joined per
  entry of the graph); past that, on the quotient graph, which keeps an
  eliminated column as the set of columns it joins and takes columns with
  the same neighbours as one. Runs of columns with the same rows below them
  (the two coordinates of a point, the six of a body, a separator) are
  factored as one dense block each. On a grid of 5000 parameters held by
  distances the order took 30 ms and takes 3–4, a factorisation 3.2–3.7 ms
  and 1.7, and the cold solve 81 ms and 39 (median of five alternating
  rounds; C-02, which asked for 50); a column that is a supernode by
  itself is still gathered in a dense column, so where little fills in a
  factorisation costs what it did. The other benchmarks are level, an
  assembly chain of 40 bodies 17% quicker. The diagnosis keeps its order
  (see the roadmap). `faer` was measured against both and is not taken:
  its AMD is about 3 ms quicker on that grid, its factorisation slower.
- **A solve whose dogleg runs out of iterations is made once more from where
  it started, with Levenberg–Marquardt steps** (`(JᵀJ + μI)·h = −Jᵀf`, `μ`
  from a thousandth of the largest entry on the diagonal of `JᵀJ` and then
  by Nielsen's rule), with as many iterations again; when that fails as well,
  the end nearer to a solution is kept, and `SolveResult::iterations` counts
  both. All three families. A solve that converges or stalls never takes
  them and is as it was, to the bit: of every core solve in fourteen test
  suites (422 thousand, release), the 104 727 converged or stalled outcomes
  whose solve still happens all come out the same; 59 belong to solves that
  no longer happen, mostly restarts that a linkage no longer needs. Of 1620 random linkages of
  5 to 20 bodies with one to six loops closed by distances, balls or hinges,
  from the origin or with the parts anywhere, 1495 are solved without a
  restart (1414 before), 1542 with one (1507), 1603 with five (1584) and
  1613 with twenty (1603); of the 60 of 20 bodies with six ball loops, 58
  with five restarts (49). Of the 2D corpus's 5748 solvable starts drawn off
  by 1 to 30 times their size, 17 do not converge (27). A solve that fails
  by running out of iterations takes up to twice as long to say so. A drag's
  correctors and an assembly's motion steps, where running out of iterations
  says that a step is too long, take it shorter instead, as before.
  `assembly_alternatives` finds more: 183 in 35 of the assembly corpus's 326
  defined cases (142 in 34).
- `add_constraint` and `replace_constraint` of every family check the
  constraint (`check_constraint`, which the 3D sketch and the assembly have
  now too) and panic, saying what is wrong, with one that does not fit;
  `try_add_constraint` and `try_replace_constraint` say it instead
  (`SketchError::ConstraintOutOfRange` and
  `AssemblyError::ConstraintOutOfRange` for a slot that is not there), and
  an assembly's refuses a constraint in a joint's slot that leaves a drive
  of it without its coordinate. `would_add` panics as `add_constraint` does.
  A model read with `serde` directly or changed through its public fields is
  still checked by `validate`. The crate docs list what still panics
  ("What is not there").
- `fix_param` and `fix_entity` of a 2D and a 3D sketch say whether they held
  anything (`false` for what is not there, removed, or held already), as the
  `unfix_` calls do.
- Every assembly call given poses checks that there is a position and a
  rotation for each component slot, and panics saying so; `measure` and
  `joint_coordinate` give `None`. (They panicked deep inside, or not at
  all.)
- `Sketch::point`, `line_start`, `line_end` and `center` only name the
  point, in every build: what takes it checks it (`Sketch::has_point`, new).
  A drag of a point that is worked out rather than stored (an arc's end)
  drags what it is worked out from in a debug build too, as it did in a
  release build; `begin_drag` and `auto_dimensions` panic on a point that is
  not one of the sketch.
- `SpaceConstraint::equation_count` takes the entities, as
  `Constraint::equation_count` does: how many equations a copy has depends on
  what it copies.
- `SpaceSketch::sensitivities` and `derivatives` take the slope of a 3D
  dimension's equation over its value as it is (minus one for a length, minus
  the sine of an angle for one whose equation compares cosines), where they
  took a difference of residuals: the same numbers to about `1e-10`.
- `derivatives` of every family reads what is the same for every parameter
  once per component: the slope of each row's value and the relations of the
  rows. The same numbers to the last bit; an assembly chain of 500 bodies in
  163 ms rather than 7.9 s, a 2D chain of 1800 parameters in 22 ms rather
  than 77, a braced 3D truss of 780 in 53 s rather than 74.
- A 3D sketch (without workplanes) and an assembly keep their structure from
  one solve to the next, as a 2D sketch does: the components and, per
  component, what its solve lays out (the columns its equations list, the
  layout of its Jacobian), while the topology revision holds and so does a
  digest of what a host may edit directly (a 3D sketch's entity list, an
  assembly's constraint list). An assembly is solved through a shared
  reference, so it keeps them behind a lock; a clone starts with what the
  original kept, and `==` does not look at them. Every family now keeps with
  that the ordering and pattern of a component's sparse factorisation, which
  each solve used to work out again. Solved again after a change of one
  value, a braced 3D truss of 780 parameters takes 1.4 ms rather than 3.2,
  and an assembly chain of 500 bodies 5 ms rather than 16 (of which 11 were
  that ordering); a solve that kept nothing gives the same result as one
  that kept everything, to the last bit.
- `advise` of every family checks a value it offers for a dimension of a
  conflict where the model solved without that dimension, rather than from
  where the host has it. That solve already meets the value, so the check
  no longer walks the dimension there; when another dimension already holds
  the value, every step of that walk is a contradiction. A 2D chain of 1800
  parameters, its first bottom given a second length of 123, is advised in
  34 ms rather than 0.6 s.

### Added

- **Curves the host evaluates; construction and external geometry; where
  two curves cross** (C-16). `Sketch::add_host_curve` takes a
  `gcs::curves::CurveSource`, the host's own curve (an edge of its kernel,
  an edge projected into the sketch), as an entity of no parameters,
  `EntityKind::HostCurve`: a contact on it slides along it and takes part in
  every relation at a point (a point on it, `TangentAt`, `NormalAt`,
  `AngleAt`, a curvature), and it can be offset. The source gives a point and
  its first two derivatives at a parameter (and, for a curvature that is to
  change alike, the third, by differences if it does not), its range, and
  whether it closes; a closed one goes round. A file keeps the entity and not
  the callback: `host_curves_missing` and `set_host_curve` give it back.
  `Sketch::set_construction` marks what is drawn to help, `set_external`
  what is the host's geometry brought in, held where it is; both are kept in
  a file and through edits. `Sketch::add_intersection` is where two curves
  cross: a contact on each held together, no freedom added. The requests
  have `construction`, `external` and `intersect`, and `describe` shows the
  marks. Tested against the sketch's own curves (a circle the host gives is
  solved as the sketch's circle is), against differences of solves, round a
  closed curve, and through a file; `examples/host_curve.rs` crosses an
  involute with its pitch circle and draws a tangent to it.
- **Cams, paths, couplings, and rods laid across each other** (C-18). An
  assembly keeps curves for cams and paths to run on
  (`ConstraintSystem::add_profile`, a curve of a 2D sketch,
  `Sketch::curve`): `ConstraintKind::Cam` keeps a roller of a radius (or a
  knife edge) on one drawn in the XY plane of a frame of another body, one
  equation, the radius its value; `ConstraintKind::Path` keeps a point in
  that plane and on the curve, two. The nearest point of the curve is read
  at each step, so no unknown is added for where the point is on it.
  `ConstraintKind::Coupling` takes any coordinate of a joint to `ratio` times
  any other, and an offset (its value): a belt, a linear coupler, a lead
  screw (gears and racks are couplings with teeth); a `Motion` follows the
  coordinates from frame to frame, so a belt of a ratio that is no whole
  number turns on turn after turn, where a solve reads an angle within a
  turn. `Relation::Across` mates two cylinders across each other, the least
  distance between their axes the sum of their radii and a gap. Each is
  tested against its formula in `tests/mechanisms.rs` (a belt, a coupler, a
  lead screw over three turns, crossed rods at three angles, a disc cam with a
  roller and an elliptical one with a knife edge, a pin in a slot on a moving
  carriage), their Jacobians against differences on every kind of curve, and
  the assembly corpus has a `mechanism` family of 18. The requests take them
  (`add_profile` names an entity of a 2D sketch's model).
- **Rigid groups and sub-assemblies** (C-19). `ConstraintSystem::add_rigid_group`
  makes bodies one rigid body: each keeps the pose it has against the
  others, the bodies stay bodies (ids, names, poses, the constraints on
  them as added), and a solve takes the group as one body, six unknowns
  however many it has, every constraint on another of its bodies carried
  onto the one that stands for it, the others put where the group has them
  (`place_members`). The diagnosis, `status`, `conflicts`, `what_if`,
  `advise`, `auto_dimensions`, `sensitivities` read it as one body;
  `mobility`, `freedoms` and `derivatives` say what each of its bodies does
  with it; a `Motion` drives and drags it, by any of its bodies. A mate
  between two bodies of a group is redundant where it holds.
  `ConstraintSystem::add_subassembly` puts another assembly in, placed by a
  frame, its names under its own (`crank/pin`): rigid, as one group with its
  constraints suppressed; flexible, with its constraints enforced, what it
  grounds in full a group of its own (its base) and free here.
  `subassemblies`, `subassembly_of_body` and `subassembly_of_constraint`
  read a report back into it. Ten rigid sub-assemblies of fifty bodies each,
  in an assembly of 501, solve from 0.01 off in 0.85 ms and are diagnosed in
  0.55 ms; put in flexible, 6.8 ms and 8.9 ms (`tests/subassembly.rs`,
  `report_rigid_subassemblies`). The requests have `group`, `ungroup` and
  `insert` (a model of an assembly), and `describe` lists the groups and
  sub-assemblies. Saved in a document, both come back as they were.
- **SolveSpace's own test models, read** (C-47, second phase). `cargo
  xtask corpus` takes the 256 `.slvs` files of SolveSpace's tests
  (`solvespace-tests`, GPL: used here, not passed on), pinned by a commit,
  and reads each group drawn in a workplane as a gcs sketch
  (`xtask/src/slvsketch.rs`): 652 of their 680 constraints are converted,
  the ones that tie two measures by a value (a difference of lengths, a
  line as long as an arc) by way of a variable and expressions; the rest
  are on a plane or a face, which a 2D sketch has not, or a distance along
  a line's direction. All 171 met as stored solve again from 0.01 and 0.1
  off. The groups free in 3D (46) are counted, not converted.
- **Sketches people drew in FreeCAD, and a gate on them** (C-47, second
  phase). `cargo xtask corpus` takes the FreeCAD parts library
  (`freecad-library`, CC-BY 3.0), pinned by a commit of its git repository:
  each of the 3 237 FreeCAD documents is checked against the commit's tree
  (its size and git object id). The converter (`xtask/src/fcsketch.rs`)
  reads FreeCAD's sketches, its geometry from points to B-splines and all
  its kinds of constraint but refraction: 160 397 of the 160 419 driving
  constraints of 8 372 sketches are converted (99.99%), and 172 088 of the
  172 118 gcs constraints they make are met as stored to 1e-9 of the size
  (the three sketches not met had a dimension changed and were saved
  unsolved). Of the 8 313 met as stored with no conflict, 8 306 solve again
  from 0.01 off and 8 147 from 0.1. `cargo xtask corpus sample
  freecad-library 40` writes 40 of them, from documents that name who made
  them and state a licence that lets them be copied with credit, into
  `tests/real_sketches/` with that credit (`README.md`), and
  `tests/real_sketches.rs` holds gcs to what it made of them: real sketches
  in the tests, which SketchGraphs' may not be.
- **Distances to the far side of a circle** (C-68). A drawing measures a
  distance to either side of a hole, and Onshape's dimensions do:
  `PointCircleDistance` and `CircleLineDistance` take `far` (the point's or
  the line's distance from the circle's farthest point, the centre's and
  the radius), and `CircleCircleDistance` takes `far1` and `far2` (the gap
  between two points on the line through the centres, each on the side of
  its circle asked for: outside one another the near sides face each other,
  and the far side of a circle is its point opposite; one inside the other,
  from the near or far side of the inner circle to the outer wall nearer it
  or across to the one opposite). They are written only when true, so a
  document of before reads and writes as it did, and a near side is solved
  as it was, to the bit. Of SketchGraphs' 2 251 distances to a far side,
  2 217 are converted (34 match no side and are read as the near one), and
  all but one are met as stored (to 2e-7 of the size).
- **Hyperbolas, parabolas, foci and weighted means** (C-13): what planegcs
  solves beside the ellipse. `Sketch::add_hyperbola_arc(centre, vertex,
  minor_radius, start, end)` is a piece of one branch,
  `c + cosh t·(m − c) + b sinh t·v`, stored as an ellipse is (its vertex is
  `PointRef::MajorEnd`, and `MajorRadius`, `MinorRadius`, `EqualMajorRadius`,
  `EqualMinorRadius` and `Concentric` take it); `Sketch::add_parabola_arc(
  vertex, focus, start, end)` is a piece of `v + t²·d + 2t·d⊥` with `d` from
  the vertex to the focus, which has no division, so a parabola that closes
  up is a point and nothing worse (`PointRef::Vertex`). A focus of an
  ellipse, a hyperbola or a parabola is `PointRef::Focus`, a point any
  constraint can name, so a conic is drawn through its foci with a
  coincidence and a `SymmetricPoint` about its centre; of an ellipse it is
  on the longer axis, of a hyperbola `√(a² + b²)` out, and of a parabola its
  own. The minor end of a hyperbola, where the asymptotes cross the tangent
  at the vertex, is `PointRef::MinorEnd` (off it). `EqualFocalLength` holds
  two parabolas to one focal length, and `Centroid { point, of, weights }`
  a point to the weighted mean of others (planegcs's `CenterOfGravity`; no
  weights, the centroid). Contacts, `TangentAt` and the other relations at a
  point, `CurveLength`, offsets, copies and rigid groups, freedoms (a new
  `Measure::FocalLength`), auto dimensions, `gcs::curves`, the file format,
  the schemas and the agent requests (`add_hyperbola_arc`,
  `add_parabola_arc`) all take them; Python and WASM have typed
  constructors for both and for the arc of an ellipse, which they lacked.
  `Sketch::infer` offers a point nearly at a focus as at it, and the axis of
  an ellipse, a hyperbola or a parabola nearly level or upright as level or
  upright (`HorizontalPoints` or `VerticalPoints` of its centre and major
  end, of its vertex and focus), as it does a line's; on the corpus with its
  relations taken out, the 19 the new cases have all come back, and what
  the others give back is as it was (22 706 of 22 741 drawn exactly, 22 134
  roughened by a thousandth of each entity).
  Of the 36 constraint types of planegcs 35 now have a counterpart (Snell's
  law of refraction is the one left, by design). The Jacobian test covers
  every new point, constraint and curve, and the 2D corpus has 44 more cases
  (558): hyperbolas and parabolas sized, through foci, tangent to a line,
  through points and of equal focal lengths, the gardener's ellipse, means,
  and the faults of each, all as labelled.
- Priorities and limits of a 3D sketch, by the rules of a 2D one:
  `SpaceSketch::set_constraint_priority` (a soft constraint gives way to every
  lower level; `satisfied_level` is the highest met) and
  `set_constraint_limits` (a 3D dimension kept between two ends instead of
  being its value: no equation while it is kept, held at the end it would
  pass, named by `conflicts` with what it is up against, `Met` or `Unmet` in
  `status`). An angle's range is of what it measures, nothing to a half turn.
  With workplanes the levels of the 3D constraints and of the sketches of the
  workplanes they name points of are one scale. A drag lets a weak dimension
  go (it takes what it measures when the drag ends) and stops where a limit
  does. Stored with the sketch (`priorities`, `ranges`; a sketch with none
  stores neither). In the agent requests, the 3D edits `set_priority` and
  `set_limits`, and `describe` gives a constraint's priority and limits in
  both families. The 3D corpus has a family with a range and one with soft
  constraints, every limit kept and every level met that can be.
- Variables and expressions of a 3D sketch, by the rules of a 2D one:
  `SpaceSketch::add_variable` (a `SpaceEntityKind::Variable`, one number),
  `SpaceConstraint::VariableValue` (its dimension) and
  `set_constraint_expression` / `constraint_expression` (a 3D dimension's
  value an `Expr` of the sketch's variables, an angle in radians). What is
  given is put in as if typed; an unknown variable is found with the geometry,
  first set to what its dimensions measure (not yet on a sketch with
  workplanes), and costs next to nothing to move in a solve or a drag. A
  dimension with an expression drives nothing in `derivatives` and
  `sensitivities` (what gives its variables does), is kept by the witness of
  `status`, and `conflicts` takes in what gives its variables their values.
  `auto_dimensions` offers what an unknown variable is worth first; removing a
  variable removes what uses it, and `compact` renumbers expressions. In the
  agent requests, the 3D edits `add_variable` and `set_expression` (variables
  by name), and `describe` gives a 3D dimension's expression. The 3D corpus
  has a family whose distances are expressions, given ones as good as typed
  (3/3) and unknown ones found (3/3).
- `Sketch::infer` and `SpaceSketch::infer`: a point alone (a point entity, a
  point on a curve, an apex) is near another by the size of what the sketch
  already puts in one place with it (the end of a line it is held to: the
  line's length), not by the drawing's, which grows with the drawing: in a
  row of 100 rectangles, each held by a point at its corner, the corner
  points next to each other were nearly in one place, and a two-point case
  of that is in `tests/infer.rs`. What the sketch says already in so many
  words (corners joined, sides level or upright, points at one height or one
  above the other) is passed over before the diagnosis, and with nothing left
  to offer there is no solve and diagnosis at all. `infer` on a 2D chain of
  1800 parameters, 1.2 s → 12 ms; on a 3D truss of 780, 103 → 0.1 ms. Over
  the corpus with its relations taken out, at six levels of roughness, the
  same relations come back but one.
- `Sketch::derivatives`, `SpaceSketch::derivatives`,
  `rigid3d::assembly_derivatives`: the shortest coefficients of every
  parameter are taken with one factorisation of the relations' products
  (in full, or sparse where few relations share a row) instead of conjugate
  gradients for each: a braced 3D truss of 780 parameters, 60 s → 0.3 s.
  The numbers move by rounding only (1.6e-11 at most of values up to 71).
- What would define an assembly: `rigid3d::assembly_auto_dimensions`, as
  `auto_dimensions` is of a sketch. A drive of each coordinate of each joint
  (the turn of a hinge, the slide of a slider, the three of a planar joint),
  a body held where it is (in full, or at its origin), and for what is left,
  distances from points of a body to those of one that is held; each taken
  when it takes a freedom no other does, so together they leave none and
  repeat nothing. `advise_assembly` offers them for an assembly that can
  still move (it offered none), and the agent requests have the query
  `auto_dimensions` of an assembly. All 15 free cases of the assembly corpus
  come out defined.
- Drags and motions as requests (`gcs_host::agent`, and so the MCP server).
  The edit `drag` of a 2D sketch and of a 3D sketch takes the handles and,
  frame after frame, a cursor for each (`[x, y]`; in 3D a point or the line
  under a pixel), drags, and ends with a solve: the answer has what each frame
  did and the solve's outcome. An assembly's `drive` takes values frame after
  frame in one `rigid3d::Motion`, so that it goes straight on where two ways
  meet, and its `drag` takes bodies by points of them; each frame can give the
  poses (`"poses": true`). A request holds no session, so every frame of a
  drag is in the one edit, and the same request answers the same to the bit.
  Not of a workplane's sketch, nor of a 3D sketch with workplanes, yet.
- Copies in a 3D sketch: `SpaceSketch::add_copy(of, by)` and
  `try_add_copy` draw the image of an entity and keep it so
  (`SpaceConstraint::Copy`), `SpaceBy::Mirror` in a plane, `Move` by times the
  way between two points, or `Turn` about a line (the angle the constraint's
  value: set, walked, given by an expression, with its derivatives). A copy
  holds what its entity is rather than how it is stored, so it takes as many
  freedoms as the entity has and repeats nothing: a point where the image of
  the original's is, a direction (an axis, a normal) along the image of the
  original's, a cylinder's axis through the image of its point, a plane
  through the image of the original's foot, radii and angles equal. Every
  kind but a variable; a circle or an arc only moved (its plane is its frame).
  In the agent requests, the 3D edit `add_copy`, by name. The 3D corpus has a
  family with a copy (120 cases): every copy follows its original (3/3) and
  takes no freedom (3/3), a turned one turns with its angle (1/1).
- Dragging a 3D sketch: `SpaceSketch::begin_drag`, `drag_to` and `end_drag`,
  as a 2D sketch's (the constraints kept, the handles as near their cursors as
  they go, no frame turning it over onto another branch, `SpaceDrag::within`
  for a budget of iterations). A cursor is a point or the line under a pixel
  (`rigid3d::Cursor`, as an assembly's drag takes). Not yet on a sketch with
  workplanes.
- `SpaceSketch::status` and `assembly_status` tell a constraint dependent
  only where the geometry stands (`Singular`) from a redundant one, at a
  witness configuration, as the 2D status does: the same relations away from
  where it stands, every dimension at what it measures there (a 3D sketch
  with workplanes does not yet). And `SpaceSketch::mobility`, which of its
  parameters can still move, a way a parameter is stored (a plane's normal
  along itself) counting as none.
- Handles of a curve (issue #5). `Constraint::DerivativeAt { at, from, to,
  times }` holds the derivative of a curve at a point of it to `times` the
  way from one point to another: a handle that the curve's direction and
  speed there follow in a solve, moved, held, or given a length or an angle,
  on a spline, an arc, a circle or an ellipse (its value is `times`, which a
  host gives anew). `Sketch::add_spline_handles(degree, points)` makes a
  spline through the points with one at each, at the derivatives the spline
  through them alone has there (`Spline::through_handled`), its rate all the
  chords over a third of those beside the point; held where they are, the
  curve is as it was made. In the agent requests, the edit
  `add_spline_handles`, the points and handles named.
- `Stop::during(f)`: a call with a time, or one to call off, over a query as
  over a solve. Every solve in it stops when it does, and the long loops of
  `alternatives` (its flips and its tries) and of `derivatives` between
  them; it is `None` when it was stopped, or a call it is made in was.
- A request by name may be given a time, `"seconds"`, for all it asks: past
  it the answer is `{"answer": "interrupted", "at": …, "message": …}`, with
  the answers to the queries before (`results`), and no edit is made. The
  MCP server gives each call a minute (`CALL_SECONDS`) and tells an agent
  that ran out of it so, with what was answered.
- The rest of the 2D vocabulary in the agent requests (`gcs_host::agent`, and
  so the MCP server): the edits `add_ellipse_arc`, `add_spline` (control
  points), `add_spline_through` (through points, a contact named at each),
  `add_offset_curve`, `add_copy` (by a mirror, a move or a turn, the copy and
  its constraint named), `add_rigid`, `set_expression` (an expression over the
  variables, by name), `flip_all`, `flip_turn` and `restore_sides` with the
  query `sides` (of a 2D sketch on its own: not on a workplane, where the 2D
  edits that add are made too). `describe` gives a spline's degree and knots
  and a dimension's expression. The host's `Sketch` has each of them,
  checked: what would make the solver panic is an error.
- `Stop::set_clock(now)`: a clock the host gives, in seconds, for the solver
  to keep its times by (`Stop::after`) where the standard library has none.
  The first one given is kept, for every solve after.

## 0.4.0 — 2026-12-16

What an agent could do with a 2D sketch it can do with a 3D sketch and an
assembly: edit and ask about one by name in one request (and through the MCP
server), be told what is wrong with it and what would mend it, read how it
follows its dimensions, find its other solutions, and, of a 3D sketch, have
what a rough drawing nearly is read from it. The MCP server's tools are of
the three families now, under new names.

### Upgrading from 0.3

- The MCP server holds models of a family by the name `model`: `new_sketch` is
  `new_model` (with `family`, `"sketch"` by default), the 2D tools
  `edit_sketch` and `query_sketch` take `model` where they took `sketch`,
  `list_sketches` is `list_models`, and `constraint_kinds` lists a family's
  (`family`, `"sketch"` by default) with its kinds of point as `{"kind": …}`.
  A client that calls the tools by name calls these.
- `gcs_host::agent::schema()` and Python's `gcs.agent_schema()` give the
  schemas family by family: what was `["edit"]` is `["sketch"]["edit"]`.
- `Advice`, `Fix` and `Inference` take the constraint type of their family,
  the 2D `Constraint` unless said: code that names them as before compiles
  as before.

### Added

- **Requests by name of a 3D sketch and of an assembly
  (`gcs_host::request`).** What a 2D sketch had, the other two families have
  now: an `edit` request makes a list of edits whole or not at all, a `query`
  request answers a list of questions, and everything is called by the name it
  is given. The model's `family` says which edits and queries there are; an
  edit without a model starts from an empty one of the request's `family`
  (`"sketch"` if none).
  - A 3D sketch adds points, lines, planes, spheres, cylinders, cones, tori,
    circles, arcs, splines and workplanes (a point and a direction are
    `[x, y, z]`), constrains, removes, sets values, enables, fixes, names,
    solves, flips and compacts; it is asked to describe itself, its freedoms,
    diagnosis, status, conflicts, what a constraint would add, what one
    measures, sensitivities and the dimensions that would define it. The 2D
    sketch on a workplane is edited by the 2D edits, inside the edit
    `{"edit": "workplane", "workplane": 0, "edits": […]}`, its names its own;
    a 3D constraint takes a point of it as `{"OnWorkplane": {"workplane": 0,
    "point": {"LineEnd": "beam"}}}`, the name in that sketch; an answer calls
    what is of it `{"workplane": 0, "constraint": "level"}`. An entity of it
    removed takes the 3D constraints on its points with it.
  - An assembly adds bodies (a position, and a rotation as the quaternion
    `[x, y, z, w]`), places them, grounds one where it is, constrains (in a
    constraint, a body and the joint a drive, a limit, a gear or a rack works
    on are called by name), removes, sets values, enables, names, solves and
    compacts; it is asked to describe itself (each body's pose, each
    constraint and what it measures), its freedoms, diagnosis, status,
    conflicts, what a constraint would add, what one measures and
    sensitivities.
- **Advice for a 3D sketch and an assembly: `SpaceSketch::advise` and
  `gcs::rigid3d::advise_assembly`**, as `Sketch::advise` gives it of a 2D
  sketch: each conflict with the value each of its dimensions (and drives)
  would mend it at and each member to take out, each redundant constraint,
  and what can still move, with the 3D dimensions that would define a 3D
  sketch (an assembly has none to offer yet). A 3D sketch's are in the
  numbering of reports, a dimension of a workplane's sketch among them. The
  agent's query `advise` gives it for every family, each fix an edit to make
  as it is (one of a workplane's sketch inside a `workplane` edit). On the
  generated corpora every fix of every conflict mends it (18 conflicts of
  the 3D one, 26 of the assembly one), every dimension and drive in a
  conflict has a value that does, and the dimensions offered define every
  free 3D case.
- **Derivatives of a 3D sketch and of an assembly:
  `SpaceSketch::derivatives` and `gcs::rigid3d::assembly_derivatives`**, as
  `Sketch::derivatives` gives them of a 2D sketch: how every parameter follows
  every active dimension (by the implicit function theorem, a component
  factored once), or none where it is not determined. A 3D sketch's
  parameters are its own and then each workplane's sketch's, its dimensions
  those of the numbering of reports; an assembly's are six a body, its move
  along X, Y and Z and its turn about its own x, y and z axes, by its
  dimensions and drives. Against central differences of solves: 441 pairs of
  the generated 3D corpus to 1.2e-10, 19 194 of the assembly corpus to
  8.1e-8. The agent's query `derivatives` gives them by name for every
  family (an assembly's as `move` and `turn` of each body).
- **Other solutions of a 3D sketch and of an assembly:
  `SpaceSketch::alternatives` and `gcs::rigid3d::assembly_alternatives`**, as
  `Sketch::alternatives` finds them of a 2D sketch: from each flip (of a
  sketch) and from starts around it, the nearest first, the same every time,
  none for a model that can still move. Two are told apart by what they are:
  a plane, a cylinder or a torus with its normal or axis the other way, or its
  axis point slid along the axis, is the same; a rotation and its negative are
  the same turn (taken as stored, the assembly corpus would offer 1015 in 325
  cases rather than 142 in 34). An alternative of a 3D sketch is its
  parameters and then each workplane's sketch's, of an assembly the pose
  numbers of each body. The agent's query `alternatives` and edit
  `take_alternative` are there for every family.
- **Inference in 3D: `SpaceSketch::infer`**, as `Sketch::infer` reads a rough
  2D drawing: points in one place, a line along an axis or a plane across one,
  lines or planes parallel or square, two lines that meet of one length,
  spheres or circles of one radius, a line in, square to or along a plane, a
  point on a plane, a line (at its middle), a sphere or a cylinder; settled so
  that, added all at once, it solves and repeats and contradicts nothing. It
  settles one relation at a time, the newest of those that could go alone
  (of a relation of two equations one row may be implied and not the other,
  as of a box's last edges), keeping one where the sketch would not solve
  from the drawing without it. On boxes of twelve edges, upright or turned,
  their corners and directions taken out, every relation comes back drawn
  exactly and a thousandth off. The agent's query and edit `infer` are there
  for a 3D sketch.
- **The MCP server for every family.** `gcs.mcp` holds models of the three
  families by name: `new_model` makes one of a family, `edit_sketch`,
  `edit_space` and `edit_assembly` edit one (with `queries` after, as before),
  `query_sketch`, `query_space` and `query_assembly` ask about one, each with
  the schema of its family's edits and queries; `constraint_kinds` lists a
  family's constraints (and its points, or its faces and relations).
- `SpaceConstraint::renumber`, public as `Constraint::renumber` is: what a host
  keeps of a 3D sketch it compacts, it renumbers with it.

### Changed

- `gcs_host::agent::schema()` (and Python's `gcs.agent_schema()`) gives the
  schemas family by family: `{"sketch": {"edit": …, "query": …}, "space": {…},
  "assembly": {…}}`.
- The MCP tools take the name of a model as `model` (it was `sketch`);
  `new_sketch` is `new_model` (with a `family`), `list_sketches` is
  `list_models` (each name with its family), and `constraint_kinds` takes a
  `family`. A model is edited and asked about by the tools of its family only.
- `Advice`, `Fix` and `Inference` are of the constraints of a family:
  `Advice<C>`, `Fix<C>`, `Inference<C>`, `C` the 2D `Constraint` unless said.
- `SpacePointRef` is `Hash`.
- `PoseSolveOptions` reads with any field left out at its default, as
  `SolveOptions` does (`{"tolerance": 1e-9}` is options).

## 0.3.1 — 2026-12-15

What came after 0.3.0 the same day, all of it additive: curves taken out of
a sketch to evaluate by themselves (for cams in a multibody crate), a spline
through many held fit points solved as a band, a drawing moved far by what holds
it moved with it, a 3D sketch drawn with no slope read as `conflicts()` has it,
and an arc of a whole turn, to rounding, running over one. Nothing in it breaks
what builds on 0.3.0.

### Added

- **Curves taken out of a sketch: `Sketch::curve` and `gcs::curves`.** A
  `Curve` is a curve of the sketch (a line, a circle, an arc, an ellipse or
  an arc of one, a spline, an offset with the curve it is of) owned, with its
  parameters as they stood: `Clone`, `PartialEq`, `Debug`, and serde under the
  `serde` feature, read back only if it is a curve. It is evaluated by the code
  the solver evaluates it by: `at(t)` gives `C(t)`, `C'(t)` and `C''(t)`
  (`Jet`); `range()` the parameters it runs over, `is_closed()` whether it
  closes on itself (a whole circle or ellipse, a curve whose ends meet),
  `breaks()` where a spline's pieces meet; `nearest(p)` the parameter of its
  point nearest to `p` within its range (worked out for a line, a circle and an
  arc; for the rest the nearest of every low of the distance found between 64
  places a piece, and of the ends, each closed in on); `extremes(n)` where
  `C'(t) · n` is nothing, closed in on from a change of sign; `kind()`,
  `params()`, `spline()`, `offset()`. For a host that is no solver: a
  multibody crate's cams, which take their profiles from a sketch.

### Fixed

- **An arc of a whole turn, to rounding, runs over a whole turn.** An arc from
  `a` to `a + 2π` whose span rounded to a hair under a turn (3 of 20 starts
  tried) ran over nothing: its end was taken from the turn after its start. A
  span within the tolerance of the ends of a turn is a whole turn now.

- **A drawing moved far by what holds it is moved with it.** Replacing a
  `Fixed` so that it holds its point much further away than the drawing is
  large stalled the solve or brought it out on another branch, and could
  arrive with a side no constraint holds mirrored (a triangle's third corner,
  a 3D point placed by distances): a dimension changed by much is walked
  there, the place of a `Fixed` was not. Now a component whose holds have all
  moved by the same amount, and which was solved, is moved with them before
  the solve (2D and 3D sketches): there it is a solution, in the configuration
  it had, in no iterations. In 2D a roughly drawn one is solved from where it
  was drawn, and again from where it is moved with its holds if that does not
  arrive. A component that something else anchors too (a hold that has not
  moved, a held point, in 3D a plane) is left where it is, and a solve that
  fails puts the drawing back where the host had it. Measured on a 4 by
  3 rectangle turned by 0.6 rad, its corner moved from the origin to as far as
  (1000, −500): every move used to stall or flip, every one now arrives.

- **A 3D sketch drawn with no slope reads as `conflicts()` has it.** Two points
  drawn in one place and given a distance twice, consistently, read
  conflicting in a 3D sketch (with workplanes or not, in space or on a plane),
  where `conflicts()` found no conflict: the diagnosis solves a component
  that reads conflicting before it reads it, and from a start with no slope
  that solve does not move. As a 2D sketch has since 0.3.0, a solve that
  stalls is started again from a nudge of those components alone; the
  consistent copy now reads redundant (and, where it stands, unmet), a real
  contradiction still conflicting.

### Changed

- **A spline through many held fit points solves as a band.** A point at a
  place of a spline that stays where it is through a solve (an end, or a
  contact whose place is held, as every fit point of
  `Sketch::add_spline_through` is) is in the Jacobian with the `degree + 1`
  control points that have a share there rather than with all of them; the
  sketch keys the plans it keeps by where on the spline each held place is, so
  that one moved there by `set_params` is laid out again. Measured in release,
  every fit point held, a solve that takes no iteration and one that moves a
  fit point: 200 fit points 1.3 s and 1.4 s before, 1.7 ms and 2.1 ms now; 500
  fit points 40 s and 33 s before, 4.6 ms and 5.5 ms now (the diagnosis
  0.73 s, now 2.2 ms). A contact that slides still lists them all.

## 0.3.0 — 2026-12-15

Phase P9 of [docs/CATCHUP_PLAN.md](docs/CATCHUP_PLAN.md), choosing between the
solutions of a sketch; the items of the gap analysis (drags that read
priorities and keep to a budget, the assembly vocabulary, a model checked when
read, typed WebAssembly and Python bindings, restarts, scale, compaction); and
the three steps of [docs/AI_NATIVE_ROADMAP_20261207.md](docs/AI_NATIVE_ROADMAP_20261207.md):
names, a JSON Schema, requests by name and an MCP server, advice, inference,
stops, derivatives, alternatives, a benchmark and a judge; and a spline
through fit points. 0.2.1 is what of it main had at `773f291`, before its two
breaking assembly changes.

### Upgrading from 0.2

- An assembly constraint has no mate id: every `rigid3d::Constraint`
  constructor has lost its first argument, and `diagnose_assembly` returns the
  sketches' `Diagnosis`, constraints by slot (`AssemblyDiagnosis` is gone).
  Name a constraint (`ConstraintSystem::set_constraint_name`) to know it by a
  word of your own.
- An assembly's solve says what a sketch's does, under the same names:
  `PoseSolveResult::success` is `converged`, `error` the residual's RMS, and
  `PoseSolveOptions::tolerance` an RMS (see below).
- `interchange::Model::Assembly` holds its system boxed.
- `SolveStatus` has a variant more, `Interrupted`: a match on it needs an arm.
- `SolveOptions` and `PoseSolveOptions` have a field more, `stop`: a literal
  of them without `..Default::default()` needs it.

### Added

- **A spline through fit points: `Sketch::add_spline_through` and
  `Spline::through`.** `Spline::through(degree, points, derivatives)` works
  out the spline of a degree that passes through points in order (global
  interpolation as in *The NURBS Book* §9.2: parameters as far apart as the
  chords, knots averaged from them, a control point for each point and one
  more for each derivative given) and returns it with its control points and
  the parameter it passes each point at, or says what is wrong (two points in
  a row at the same place, a degree too high for the points, …). The system
  is solved band by band: 500 points with 50 derivatives at once.
  `Sketch::add_spline_through` adds that spline and on it a contact at each
  point with its place along the curve held, a fit point. Held where they
  are, the fit points define the spline; one moved, dimensioned or dragged
  takes the curve with it. A derivative given is a control point more, whose
  direction a `TangentAt` with a line holds. Not yet: a periodic one, and a
  fit to many samples within a tolerance (ROADMAP). Measured: a sketch solve
  of one costs as a dense one (100 fit points held, 0.15 s; 200, 1.2 s in
  release), as a point on a spline is in the Jacobian with every control
  point (ROADMAP, Performance).
- **A benchmark and a judge: `interchange::evaluate` and `gcs-eval`, and the
  corpora written out.** `evaluate(model, reference, options)` solves a copy of a
  model where it stands and says what it comes to (`Evaluation`: converged, its
  status, the freedoms left, how many constraints are redundant and how many
  conflict, whether it is fully defined) and, for a 2D sketch against a
  reference, how like it it is by the names they share (`Likeness`: matched,
  missing, the worst and mean distance of their points and radii after the
  rigid motion that fits them best). `gcs-eval [--reference ref.json] files…`
  prints it, a line of JSON a file. Each corpus has an ignored test
  `export_benchmark` that, with `GCS_BENCHMARK=<dir>`, writes its cases as
  documents with their labels (959 in all, about 16 MB). Judged by `gcs-eval`,
  every 2D and 3D case comes out as labelled (the ten singular 2D cases as
  redundant, as they are where drawn).
- **Other solutions of a sketch, the nearest first (`Sketch::alternatives`,
  `gcs::Alternative`).** Of a sketch its dimensions define: the other ways a
  mechanism goes together, a figure turned over, an arc on the other side.
  Looked for from each constraint with a side flipped and from starts around
  the sketch at a tenth of its size up to three times it, the same each time;
  what converges and was not found already, nearest first. All of them are
  not offered: in the 2D corpus they are many (64 tries found up to 43 for a
  case, more tries more), and the near ones are what is worth having. On the
  corpus's 283 defined cases, 694 are offered (16 tries), every one a solution
  apart from the rest. The host, the Python binding and the agent requests
  have it (the query `alternatives`, by name, and the edit `take_alternative`).
- **Derivatives of the solution, and variants solved at once
  (`Sketch::derivatives`, `Sketch::solve_variants`).** `derivatives()` gives,
  for every parameter, how far it moves per unit change of each dimension it
  depends on (the implicit function theorem, where the sketch stands), or
  `None` where it is not determined; a dimension given by an expression drives
  through its variables, as `sensitivities` has it. One elimination per
  component (`sensitivity::parameter_derivatives`). On the 2D corpus: 17 225
  derivatives of 335 cases are what central differences of solves give, worst
  3.3e-8, and every case its dimensions define has every free parameter
  determined. `solve_variants` solves each of a list of dimension values on a
  copy of the sketch, side by side with the `rayon` feature, each as a copy
  solved alone to the last bit. (A start predicted from the derivatives was
  measured and left out: it takes the iterations down five to twenty times
  and the time not at all.) The host's sketch and the Python binding have both,
  and the agent requests the query `derivatives`, by name.
- **A solve can be given a time, or called off (`SolveOptions::stop`,
  `PoseSolveOptions::stop`, `gcs::Stop`).** `Stop::after(limit)` stops a solve
  that is not done by then; `Stop::new()` one that another thread calls off
  (`stop()`, on any clone). The Newton loop and the small blocks look at it
  every iteration; a solve told to stop ends with the new
  `SolveStatus::Interrupted` (between `MaxIterations` and `Stalled`), what it
  had not solved put back as `on_failure` says, and is not restarted nor walked
  on to a changed dimension. Not given one, a solve is as it was, to the last
  bit; a solve stopped by the clock is not one to make again to the last bit.
  Not written out with the options. The agent's `solve` edit takes `seconds`,
  and the MCP server gives a solve that has none 30.
- **Inference: the relations a rough drawing nearly has, as constraints
  (`Sketch::infer`, `gcs::infer`).** Points nearly in one place, lines nearly
  level, upright, parallel or square, lines that meet nearly of one length,
  circles nearly of one radius or about one centre, a line or a circle nearly
  touching a circle, a point nearly on a line or a circle or at the middle of a
  line, centres and points nearly level or upright: each with a confidence, one
  where the drawing has it exactly down to nothing at the tolerance
  (`Tolerances`: one degree, and one hundredth of the size of what is related).
  What is offered can be added all at once: the sketch then solves from where
  the drawing stands, and none of it repeats or contradicts the rest there.
  Measured on the 2D corpus with its 22 741 relations taken out: drawn exactly,
  22 707 come back; roughened by a thousandth of each entity's size, 22 134;
  999 in 1000 of what is offered holds in the design; every case solves with
  it. The agent requests have the query `infer` (to look first) and the edit
  `infer` (each relation a constraint of its own, to take out by itself).
- **Advice: what is wrong with a sketch, and what would mend it
  (`Sketch::advise`, `gcs::advice`).** Each conflict, with taking out each of
  its members and, for a dimension of it, the value the rest make it (the sketch
  solved without it measures it so; given only when, given it, the dimension is
  in no conflict); each redundant constraint outside a conflict, with taking it
  out; and, for a sketch that can still move, the entities that can and the
  dimensions that would define it, each taking a freedom and repeating nothing.
  Every fix offered for the 35 conflicts of the 2D corpus mends it, every one
  of the 48 dimensions in them has a value, and the 42 cases that can move are
  defined by the dimensions offered. The `advise` query of `gcs_host::agent`
  answers it by name, each problem with its cause (what a dimension asks, what
  the rest make it; what a redundant constraint repeats) and its fixes as
  edits to make as they are.
- **An MCP server (`python -m gcs.mcp`, `gcs-mcp`).** The Python package serves
  the Model Context Protocol over standard input and output (no dependency
  beyond the package): `new_sketch`, `edit_sketch`, `query_sketch` (the edits
  and queries by name, their input schema made from the Rust types),
  `constraint_kinds`, `get_document`, `load_document`, `list_sketches`; it holds
  sketches by name, and a list of edits that cannot be made whole leaves its
  sketch as it was. The package also has `gcs.schema(kind)` (the interchange
  schemas) and `gcs.agent_schema()` (of the edits and queries, made by
  `gcs_host::agent::schema` with the host's `schema` feature).
- **Requests by name: a 2D sketch edited and asked about in one JSON call
  (`gcs_host::request`, `gcs_host::agent`).** An `edit` request makes a list of
  edits to a sketch (or to a new one): add points, lines, circles, arcs,
  ellipses, contacts and variables, constrain, remove, set values, limits,
  priorities, weights and names, fix and unfix, solve, flip, solve near a point,
  compact; a `query` request asks a list of questions: describe, dof,
  diagnose, status, conflicts, freedoms, would-add, measure, sensitivities,
  auto-dimensions. Every entity and constraint may be called by its name or its
  number, a text in a constraint or a point is the entity of that name, the
  answers call by name what has one, and the edits of a call are made whole or
  not at all: an error says which edit (`at`) and why. Other requests (solves
  and diagnoses of every family) are answered as `gcs::interchange::request`
  answers them. The C, WebAssembly and Python bindings' `request` is this one.
  The host's `Sketch` gains `freedoms`, `sensitivities`, `measure_constraint`
  and `auto_dimensions`, checked as its other calls are.
- **`Constraint::renumber` and `PointRef::renumbered` are public**: what a host
  keeps of a sketch it compacts it renumbers with them.
- **A JSON Schema of the interchange format.** With the `schema` feature (which
  brings `schemars`), `interchange::schema(Schema::Document | Log | Request |
  Answer)` is the draft 2020-12 schema of a document, a solve log, a request
  and an answer of `request`, made from the serde types: every family, entity
  and constraint kind a definition of its own, described by its documentation,
  `format` and `version` pinned to what this writes. The four are in `schema/`
  (a test keeps them as the crate makes them; `GCS_WRITE_SCHEMA=1` writes them
  again). Every document and log of the three corpora meets its schema, and
  what does not fit (another version, a constraint of no kind, a list too
  short for a point, a negative index, a field missing) does not.
- **Names a host gives entities and constraints (`gcs::names`).**
  `set_entity_name` / `set_constraint_name` on the 2D and the 3D sketch (and on
  the sketch of each workplane, apart), `set_component_name` /
  `set_constraint_name` on an assembly, and `names()`, a `Names` that looks them
  up both ways. A name is one entity's and one constraint's in its container,
  is kept through every edit, through `compact()` (on the new numbers) and
  through a model written out and read back, and goes with what it names when
  that is removed, free to name something else; `NameError` says why one was
  not given (empty, taken, nothing there). `SpaceSketch::reported_entity_name`
  and `reported_constraint_name` read the numbering of its reports. A model
  read back checks that every name is of something there. The typed `Sketch`
  of the bindings (`gcs-host`, WebAssembly, Python) names and looks up too.
- **Two angle dimensions that need no line drawn:
  `Constraint::PointAngle { a, vertex, b, angle_rad }`**, the angle at a vertex
  from the direction to one point to the direction to another
  (counter-clockwise; any points, an arc's ends and contacts included), stated
  as `Angle` is on the two directions, with a side a flip turns over (the
  point on the ray against the angle); **and `Constraint::ArcAngle { arc,
  angle_rad }`**, the angle an arc sweeps from its start to its end, in
  radians, taken round to within half a turn (an arc drawn a whole turn more
  meets it as it stands). Measured, set, walked to, diagnosed and flipped as
  the other dimensions are; the same angle stated both ways at an arc's centre
  is redundant.
- **`Sketch::compact()` takes out the slots of what was removed.** Removed
  entities and constraints keep their slots, so that indices stay put, and a
  long editing session only grew. `compact` numbers what is left anew, in
  the order it was (entity ids, parameter indices and constraint indices
  shift down over what is gone), and returns a `Renumbering`: the new id of
  every old one, `None` for what is gone. Everything kept keeps what it had
  (state, priority, limits, expression, weight, a change waiting for a
  solve); a constraint left on an entity that is not there goes too. A solve
  after it comes out as one before it, to the last bit, and so does the
  diagnosis under the new numbers. A drag that is running is over (its stale
  token reports a handle that is no longer there as infinitely far, where it
  used to panic). In the bindings too. `SpaceSketch::compact` does the same
  for a 3D sketch and the sketch on each of its workplanes (a 3D constraint
  on a point gone from its plane goes too), returning a `SpaceRenumbering`;
  `ConstraintSystem::compact` for an assembly's bodies and constraints, the
  joints a drive, gear, rack or limit names renumbered with them, and
  `Renumbering::kept` renumbers the host's poses. Each solves after it as
  before, to the last bit (tested on a geared, driven assembly and a 3D
  sketch tied to a workplane).
- **What is held is let go again: `unfix_param` and `unfix_entity`**, and
  `is_param_fixed` to ask, on the 2D and the 3D sketch (and `unfix_entity` in
  the WebAssembly and Python bindings). `fix_param` and `fix_entity` could
  only hold. Letting go moves the topology revision, as holding does; `false`
  says there was nothing held, or that the entity has been removed, whose
  parameters stay held.
- **Sketches restart a solve that does not converge: `SolveOptions::restarts`**
  (none by default), as assemblies do theirs. Each restart moves the free
  parameters of the components the failed solve did not meet off where it
  left them, by a tenth of the component's size more each time (an angle or a
  place on a curve by as much of the step it is limited to), from one seed,
  and solves again; the first that converges is kept, with the iterations of
  all. When none does, the sketch and the result are as the first solve left
  them but for the iterations. What is to find a solution near one place does
  not restart: a flip, a help point, the end of a drag. The 2D and 3D
  sketches have them (a 3D sketch with workplanes, each plane solved on its
  own as a 2D sketch and the rest together as one), and
  `PoseSolveOptions::from` takes them over. Measured on the 2D corpus: of its
  1437 solvable starts drawn off by 3, 10 and 30 (three seeds each), 8, 9
  and 10 did not converge (none by 1); five restarts solved 25 of the 27, at
  63 to 338 iterations in all.
- **A Python binding** (`bindings/python`, the package `gcs`), made with PyO3
  and maturin: one wheel for CPython 3.9 on (the stable ABI). It has the
  typed `Sketch` of the WebAssembly binding with Python's names (`add_line`,
  `begin_drag(handles, budget=None)`, `drag_to(drag, [(x, y)])`, …) over the
  same checks (`gcs-host`), raising `ValueError` for what does not fit, and
  `request`. Points and constraints are dicts; results are dicts that the
  package types (`SolveResult`, `DragFrame`, `Diagnosis`, … as `TypedDict`s,
  there at run time), and a stub types the classes. Its tests run on 3.9 and
  3.13, and mypy's `stubtest` holds the stub to the module; a CI job makes
  the wheel and runs both.
- **The WebAssembly binding has a typed `Sketch`**, for a host in JavaScript
  or TypeScript that edits and drags a sketch rather than sending it whole
  with each request: built (points, lines, circles, arcs, ellipses, contacts,
  variables), constrained, solved, diagnosed (`diagnose`, `status`,
  `conflicts`, `dof`, `wouldAdd`), flipped, solved near a help point and
  dragged a frame at a time (`beginDrag(handles, budget?)`, `dragTo`,
  `endDrag`), read and written as a document of `gcs::interchange`. Points,
  constraints, options and results are plain objects in that JSON, with
  TypeScript types. A call given what does not fit the sketch throws an
  `Error` that says what is wrong and changes nothing; the checks are in a
  crate of their own, `bindings/host` (`gcs-host`), for every binding to
  share. A run of 2400 calls of every kind with ids and numbers drawn at
  random (1792 refused, 608 answered) panics nowhere; with a check taken out
  it does. A panic of the solver
  itself (which no input should reach) is thrown as an `Error` with its
  message instead of a bare `unreachable`, the module to be loaded again
  after it (a second one is `unreachable`: Rust is still in the first one's
  hook).
- **`Sketch::check_constraint(&c)`** checks a constraint before it is added,
  as `validate` would after (under the index it would have), and adds
  nothing: for a host that adds what a user gave it. With it,
  `PointRef::stored` (where a point is stored, none for a derived one: what
  can be dragged), `Spline::count` and `EntityKind::is_curve` are public.
- **A drag frame can be given a budget: `Drag::within(iterations)`.** A frame
  walks toward its cursor in steps, each solved in full; once it has spent
  its budget of Newton iterations it takes no further step, stops on a
  solution short of the cursor (`reached` false), and the frames after
  catch up. The budget is in iterations rather than time so that a drag is
  the same on every machine and in WebAssembly. On a grid of 800 parameters
  a frame took 34 ms without a budget, 17 ms with one of 30 and 8 ms with 15,
  the dragged point at most 0.0001 and 0.003 behind its cursor and on it
  again within two frames of the cursor stopping.

- **`Sketch::flip(c)` (and `flip_with`) puts a constraint on its other side.**
  A tangency goes to the other side of its line, a horizontal or vertical
  line points the other way, the second line of an angle, a parallel, a
  perpendicular or a tangency of curves at a point runs the other way round,
  a symmetric pair changes sides; every other constraint keeps its side, and
  a second flip undoes the first. It gets there as a dimension jump does: on
  a copy where the constraint is a dimension that says how far the other
  side is (an angle turned half a turn, a centre's or a point's distance from
  a line taken to minus itself), solved straight there or walked a step at a
  time, the half turn first the way that ends nearer the angle the
  constraint stands for. One that cannot get there without turning another
  constraint over leaves the sketch as it was and says `BranchFlip`; one with
  no side gives `None`. In the 2D corpus every flip that gets there stays on
  the next solve, and on a sketch with nothing left free a second flip
  brings it back (to 1e-5 in the tangency family, to the last digits
  elsewhere). 2D only for now.
- **`Sketch::flip_turn(a, b, c)` (and `flip_turn_with`) turns three points the
  other way round**: `c` to its mirror image across the line through `a` and
  `b`, as near as the constraints let it, every constraint keeping its side.
  It is how a host asks for a branch that no constraint has a side for, such
  as the other way of putting a four-bar linkage together: a drag stops at
  the dead point rather than going through it, and a solve keeps the way it
  is put together (measured, 284 jumps of a crank to any angle and every
  drive in steps of up to 45° kept it), so there was no way across. `None`
  for three points in a line.
- **`Sketch::flip_all(&[c, …])` flips several constraints at once, and
  `Sketch::sides()` / `restore_sides(&sides)` keep the sides a sketch is meant
  to have.** What cannot be flipped alone can be together: one horizontal side
  of a rectangle cannot point the other way on its own, the two together
  can (several half turns go the same way round). `sides()` is a snapshot of
  which side every constraint is on (`Sides`, serialisable with `serde`);
  `restore_sides` flips back together whatever is on another side since. In
  the 2D corpus drawn off by a drift as large as each case and solved, 122
  of 479 solves came out turned over against where they started, but 120 of
  those were on the solved case's own sides already (the drift had turned
  things over first); the other 2 were put back. Putting a rough drawing's
  own sides back is refused where those are no solution's: 96 of the 120
  rectangle cases were drawn with both sides of a rectangle pointing up.
- **`Sketch::solve_near(point, at)` (and `solve_near_with`) solves from a help
  point**: the point put at `at` first, so that of the solutions the sketch
  has the solve finds the one nearest to it — the other crossing of a line
  and a circle, the other tangent from a point. The geometry as drawn is the
  help point of every solve already: measured, a point on a line and a
  circle went to the nearer crossing from all 1 640 starts of a grid but the
  41 exactly as far from both (which stall), and a tangent from a point to
  the tangent direction nearest the way it was drawn in 207 of 216 starts,
  the 9 others drawn exactly between two. `None` for a point worked out from
  its curve (an arc's end, a contact) or held; a solve that does not
  converge leaves the sketch as it was.
- **`SpaceSketch::flip(c)` (and `flip_with`) in 3D sketches**: a line held
  parallel to another line, to a direction, or along a plane's normal runs
  the other way, every other constraint keeping its side, the way the 2D
  flip goes (on a copy, the distance of the line's end from its start along
  the direction it runs with now taken to minus itself). Only these: the
  sense of a plane's normal or a cylinder's axis is how the entity is stored,
  not where it is, and an angle in space (`cos θ`, a double root at nothing
  and at a half turn) has no sense to turn over nor to walk round. An
  assembly's alignment is chosen already: a face mate's `flipped` says which
  way two faces or axes run, and every mate goes to it from any pose (2 720
  of 2 720 in `tests/mates.rs`); flipping one is toggling that and solving.

- **`Face::middle(a, b)`: the face midway between two of a body**, a width mate
  made of it: of two parallel planes the plane halfway, of two parallel
  cylinders the line between their axes, of two spheres the point between
  their centres. A tab centred in a groove is the middle of its sides mated to
  the middle of the walls, the planes touching with no gap; that takes the
  move across and the two turns off it (three freedoms). An edge or a vertex
  as a face was there already, a cylinder or a sphere of no radius, and is now
  tested and said.

- **A range for the gap or the angle of a mate**: `Relation::TouchWithin { min,
  max }` and `Relation::AngleWithin { min, max }`. What else the mate says
  holds as with `Touch` and `Angle` — two planes face each other, a cylinder
  lies along a plane — and those are its equations; the gap or the angle is
  free inside the range and, past an end, held at it, as a joint `Limit` is: a
  solve goes on with it held where it comes out past, and a drag stops there
  (`TouchWithin` of planes takes two freedoms, not three; `AngleWithin` none).
  An end may be infinite: a ball kept above a floor. Measured on 1760 of them
  from random poses, every face pair, either way round: all converge with the
  gap or the angle in range and the rest met, 779 held at an end, at most 11
  iterations; the diagnosis counts the freedoms as said, with no false
  conflict or redundancy. The model check gives `NoRange` for ends the wrong
  way round. (A host that matches on `Relation` meets two more variants.)
  A slot mate is two mates, now that there are these and `Face::middle`: the
  pin's axis touching the middle of the slot's walls, and its gap from the end
  of the slot within the slot's length (tested in `tests/mates.rs`).
- **An open end of a limit is stored**: a joint `Limit`, or a mate's range, with
  an infinite end was written to JSON as `null` and could not be read back.
  Now an infinite end is stored as nothing and read back as the infinity it
  was.

- **A symmetric mate**: `ConstraintKind::Symmetric` (`Constraint::symmetric`,
  `ConstraintType::Symmetric`): a face of one body and one of another are
  mirror images of each other in a plane of a third — two points (centres of
  spheres), two planes (the second's normal the first's reflected), or two axes
  (the same way round). Three equations for points and planes, four for axes;
  any of the three bodies may be the ground, and two may be one (a body's two
  sides mirrored in a plane of another centre it there). The first constraint
  of this family over three bodies: its derivatives are carried forward through
  the reflection, and checked against differences with the bodies apart and
  with two of them one. From random poses (`tests/symmetric.rs`, and 9600
  starts measured): with a face's body the free one, every start converges, in
  4 to 6 iterations on average; with the mirror's body free, every one of
  points, and 98% of planes within the default 100 iterations (all within
  2000). Two forms were measured on the way: an image of a direction stays
  where the direction lies along the mirror whichever way the mirror turns
  about it, and solves stalled there (37 of 180 planes): the face further from
  lying along the mirror is the one reflected now. Points are held in the
  mirror's own frame, which turns as it does, not twice as fast as an image
  (4 of 1200 failed the other way). (A host that matches on `ConstraintKind` or
  `ConstraintType` meets one more variant.)

- **Cones and tori as faces of mates**: `Face::Cone { origin, axis, radius,
  angle }` (the radius at `origin`, widening along the axis at `angle`, more
  than nothing and less than a quarter turn; with a radius of nothing `origin`
  is the apex) and `Face::Torus { center, axis, major_radius, minor_radius }`
  (with a tube of nothing it is a circle: a round edge). A cone lies on a
  plane by a side (two equations), a torus rests on one (one), a ball is
  outside of a cone or, `flipped`, in its seat (one), outside of a torus's
  tube or in its groove (one), and two cones that open as wide lie one in the
  other on one axis, a taper in its socket (five, the gap square to their
  sides). With cylinders and each other they are `Concentric` on one axis, a
  sphere on a cone's axis or on the circle in the middle of a torus's tube (a
  ball in a groove of its own size); `Angle` is between their axes and planes'
  normals. A cone does not touch a cylinder, nor a torus anything round, nor
  two cones of two angles: `NoSuchMate`. Measured from random poses, every
  pair with a cone or a torus, both ways round, either way flipped (3360 in
  `tests/mates.rs`, and 20 160 over six seeds): all converge, in at most 51
  iterations and 3.8 on average, the freedoms as said and no false conflict
  or redundancy. On the way there 58 of 3360 stalled: a gap from a cone to a
  ball's centre has a crease along the axis, and from a plane to a torus where
  it lies flat, where the nearest of the face jumps across; a step that would
  have to go past it to close the gap falls short however short it is
  taken. Where the least step of the row would take more than half the way
  there, the row is given to the solver changed by the least step that closes
  the gap and takes half the way, of the bodies that move (its value is the
  same, and at the solution it is the row): 0 stall. (Going all the way to the
  crease leaves 1, and not counting that the ground does not move 10.) (A host
  that matches on `Face` meets two more variants.)

### Internal

- **`rust-version = "1.88"`**, the oldest Rust the crate builds on: what of
  the standard library it uses comes in no later (clippy's
  `incompatible_msrv` holds the gate to it, and found `slice::as_chunks` the
  newest), and a CI job checks the crate on 1.88 with the newest dependencies
  that build there.
- **Crate lints**: `#![forbid(unsafe_code)]` (there is none) and
  `#![deny(missing_docs)]`. The 131 public items that had no documentation
  have it; the fields of the variants of the three constraint enums
  (`Constraint`, `SpaceConstraint`, `rigid3d::ConstraintKind`) are excepted,
  each variant's documentation saying what they are.
- **A gate on the work the benchmarks take** (`tests/work.rs`): the Newton
  iterations of every fixture of `benches/solve.rs` that solves or drags (the
  fixtures now in `benches/common/mod.rs`, shared) against the record in
  `benches/work.json`; one that takes more than a tenth (or one) more fails.
  Counts, not times: they are the same on every machine, so the gate holds
  in CI. Halving the solver's first step, tried, fails it.
- **A 3D sketch corpus by families, with labels and gates on rates**, as the 2D
  and assembly corpora have (`tests/space3d_corpus.rs`, manifest in
  `tests/space3d_corpus/manifest.json`): six families (a tetrahedron's apex, a
  line along a direction, a point on a plane, a sphere, an angle between lines,
  a mirror image in a plane), each solvable, under-defined, conflicting and
  redundant, at three sizes, 72 cases, the free geometry drawn off its
  solution. Gated exactly: the diagnosis before a solve names a conflict in
  the 18 conflicting cases and in no other, the 54 others converge with the
  freedoms they were built with and the redundant ones named, and the 36 held
  ones drawn a little off come back to the last bit.
- **A failing property case is stored** in
  `tests/properties.proptest-regressions` and replayed first by every run
  after: one found exploring with `GCS_PROPTEST_SEED` stays a test once the
  file is committed.

### Changed

- **An assembly's diagnosis reports constraints by slot, and assembly
  constraints have no mate id.** `rigid3d::diagnose_assembly` returns the
  `Diagnosis` the sketches return, its constraints by their slot in
  `system.constraints` as `assembly_status` and `assembly_conflicts` already
  had them; it read them by the host's `id`, which two constraints could share
  and which no other report used. `rigid3d::Constraint` loses its `id` field and
  every constructor its first argument (`Constraint::fixed(body, point)`,
  `Constraint::joint(a, on, b, of, joint)`, …); a host that knew a constraint by
  a word of its own names it (`ConstraintSystem::set_constraint_name`), and the
  name survives `compact()` as the id did not. `AssemblyDiagnosis` is gone.
- **`interchange::Model::Assembly` holds its system boxed**
  (`system: Box<ConstraintSystem>`), as the two sketches are: with its names an
  assembly is large to be a variant beside two boxes.
- **A 2D diagnosis drawn with no slope reads as `conflicts()` does.** A
  component that reads conflicting is solved on a copy first and read where
  that leaves it; from a start with no slope (two points in one place given
  a distance twice, consistently) that solve does not move, and the copy read
  conflicting where `conflicts()`, which starts a stalled test again from a
  nudge, found none. The diagnosis's solve is started again from a nudge
  too, of the parameters of those components alone: the copy reads
  redundant, a real contradiction is still one, and `status` and `what_if`
  read the same. (Assemblies read this case right already; the 3D sketch
  reads such rows as neither, see the ROADMAP.)
- **A small assembly solves, held to its own size.** Its equations are
  lengths beside pure numbers (angles, alignments), and the solve weighed
  them in absolute units: below about 1e-5 across the lengths counted for
  nothing beside the angles, and a body hung on a held one by a point, at an
  angle and a distance (freedom left) did not converge at 1e-6 or 1e-8, its
  first step throwing it ten times its size away; at 1e-4 it took 21
  iterations. Now each equation of a component smaller than a unit is
  measured in its own unit: the component's size for one that moves with a
  body's slide, one for the others; in the Newton solve, `status` and the
  diagnosis alike (the size is the box around the points of its constraints
  and its bodies' origins). It converges in 4 iterations at every size from
  1e3 to 1e-8, at the origin or a thousand times its size away, lengths
  within 3e-11 of its size and the angle within 3e-10; a redundant copy of
  the distance or the angle is told from one 0.2% off down to 1e-8 across
  (an angle stated the other way round, whose residual does not cancel
  exactly, read as a contradiction there with every row in the size's unit).
  Assemblies of a unit and larger solve as before, to the last bit; a
  `Motion`'s drives take the units too; its drags, which step in lengths
  already, are alike at every size (measured and gated).
- **A small 3D sketch is held to its own size**, as a 2D one is: a component
  smaller than a unit meets the tolerance in proportion to its size (the
  larger side of the box around the entities its constraints act on), and
  its diagnosis takes its thresholds from that size too. With the absolute
  tolerance, two lines from a held point, free to turn, stopped with their
  lengths 4.2e-8 of their size out at 1e-4 and 1e-6 across and 7.8e-4 at
  1e-8; now within 1e-15 at every size (`tests/scale.rs`), and a 0.2%
  conflict on them is told from a redundant copy at a millionth of a unit
  across. Models of a unit and larger solve as before, to the last bit.
- **`SolveOptions` read from JSON take the default for what they leave out**
  (`{"tolerance": 1e-8}` is enough), and a `DragFrame` is serialisable.
- **A file or a request is read only with a model to solve.** A model read
  from JSON had nothing keep it whole as the methods that build one do: an
  entity's parameters past the end of the list, a constraint on an entity
  that is not there or of the wrong kind, a workplane whose axes are not
  square, an assembly with fewer poses than bodies or a rotation of no length
  read without a word and then panicked when solved, or read the wrong
  numbers. `Model::check()` says what is wrong, in words: how the model is
  stored (`fixed` flags, per-constraint and per-entity settings, pending
  changes, each workplane's own sketch) and the model check of its family
  (`validate`). `Model::from_json`, `SolveLog::from_json` and `request` call
  it; what does not pass is `interchange::Error::Invalid(what)`, and a
  request with it is answered as an error. (A host that matches on
  `interchange::Error` meets one more variant.)
- **An assembly's solve says what a sketch's does, under the same names.**
  `PoseSolveResult::success` is `converged`, and `error` (an L2 norm) is
  `residual`, the RMS of the whole system's residuals as `SolveResult`'s
  is. `PoseSolveOptions::tolerance` is an RMS too, with the same default
  (`RESIDUAL_TOL`, 1e-10; it was an L2 norm of 1e-6, four orders and more
  looser), and `max_iterations` defaults to `MAX_ITER`;
  `PoseSolveOptions::from(&SolveOptions)` takes those three over. A drive
  frame's `residual` and an assembly's in the interchange log are RMS as
  well. Measured: an assembly takes one iteration more per cluster (the
  star benchmarks 5, 20, 40 to 9, 39, 79; a drag frame two fewer), the
  assembly corpus is as it was on every rate and drifts less (1.9e-13 from
  4.4e-13 at worst). At the flat pose of a parallelogram, where its
  equations are singular, a residual pins the pose only to its square root:
  1.4e-5 there now, 7e-6 before; the test says so. Blocks of a few unknowns
  are still solved on their own first in the sketch families only (that
  was told by the norm, and is now said).


- **A dimension of a priority above zero is a weak one to a drag.** It was
  held while a drag ran as firmly as one of level zero (a rectangle's width
  of priority 1 held its corner 2 short of the cursor); now a drag lets it
  go, as a sketcher does an unlocked dimension, and `end_drag` sets it to
  what it measures before the final solve, so the sketch keeps what the drag
  made of it. A soft relation without a value (a soft horizontal), a
  dimension an expression gives the value of, and a limit are kept as
  before. Changing a priority now moves the topology revision (what a drag
  holds has changed with it).
- **A circle tangent to a line is tangent on whichever side it is drawn.**
  `Constraint::Tangent` had the circle on the line's right only, its residual
  `(C − P) × d / |d| − r`: a circle drawn on the left was moved across the
  line, or had its radius turned negative, and the solve said `BranchFlip`.
  The residual is now `|(C − P) × d| / |d| − r`, and the equation at a contact
  point takes the line along the tangent either way round; which side the
  circle is on is held as every other side is, by its branch witness (a solve
  that ends on the other side says `BranchFlip`, a drag does not cross over).
  A circle on the right is solved as before, to the last bit, unless an
  iterate crosses the line. Of the 201 905 solves of the test suite (the three
  tests of the old side left out), those that changed are in 10 tests: two that
  draw a circle on a line's left, three drags that push one at its line, three
  property tests of random systems, one on a line of no length, and the
  corpus's what-if comparison, where 37 candidates, tangencies to a circle on a
  line's left, are redundant now and were conflicting. Every other solve, every
  corpus measure with them, is the same to the last bit.

## 0.2.1 — 2026-12-15

What main had at `773f291`, released on the branch `release/0.2` for those on
0.2.0 who cannot yet take the two breaking assembly changes that came after it:
above all the tangency fix of `6ebf91d` (an exactly drawn line–arc join stalled
under 0.2.0's signed tangency residual), with phase P9 and the gap-analysis
items up to the symmetric mate. Its entries are those of 0.3.0 above that came
before `773f291`; the changelog at the tag `v0.2.1` lists them. Nothing in it
breaks what builds on 0.2.0. The branch has since been removed; the tag
keeps the release.

## 0.2.0 — 2026-12-05

The work of phases P0 to P8 of [docs/CATCHUP_PLAN.md](docs/CATCHUP_PLAN.md):
baseline fixes, one pipeline for the three families and an editable model,
the numerical core, structure and caching, diagnosis, interaction, the 2D
vocabulary, 3D geometry and assemblies, files, logs and bindings (what is
left of them, such as real-world corpora, is in its progress sections and
in [ROADMAP.md](ROADMAP.md)); and the first items of the gap analysis
against commercial solvers
([docs/COMMERCIAL_GAP_ANALYSIS_20261205.md](docs/COMMERCIAL_GAP_ANALYSIS_20261205.md)).
The crate has a new name (see "Changed"). Several entries under "Changed"
alter behaviour or signatures, hence the minor version;
[docs/MIGRATION_0.2.md](docs/MIGRATION_0.2.md) (in Chinese) goes through
them from a host's side. Released as a git tag; not published to
crates.io.


### Removed

- **Public items that nothing in the crate uses**, or that another one has
  replaced:
  - `rigid3d::DOFAnalyzer` and `rigid3d::SolverDiagnostics`, with
    `DOFResult`, `DegreeOfFreedom` and the `Diagnostic*` types. They worked
    from the constraint list alone (a fixed number of freedoms per
    constraint, patterns of constraints) and disagreed with the diagnosis
    wherever constraints overlapped. `diagnose_assembly` gives the freedoms,
    the redundancies and the conflicts by mate id, `assembly_mobility` the
    coordinates of each body that can still move.
  - `numerics::LAMBDA` and its re-exports in `solver` and `space3d::solver`:
    no step of the crate takes it.
  - `SpaceSketch::curve_geometry`, `curve_frame` and `fixed_mask`;
    `SpaceFrame3::span_contains`, `span_offset`, `nearest_span_angle` and
    `nearest_arc_point`; `ConstraintSystem::constraints_for_component` and
    `total_dof_removed`. The data they read is public: an entity's `param`,
    `curve_frame()` and the `params` of the sketch, and
    `ConstraintSystem::constraints`.
  - The `AsRef` implementations of `Constraint` and `SpaceConstraint` for
    themselves.
- **`Constraint::residuals` and `SpaceConstraint::residuals` return nothing.**
  They returned `true`, always: `validate()` is what finds a constraint on an
  entity of the wrong kind.

### Changed

- **A diagnosis calls a constraint conflicting only where a solve fails too.**
  A dependency that holds on the solution and nowhere else (a distance of 5 with
  a horizontal 3 and a vertical 4, a tangency held twice, an arc's sweep and its
  length) disagrees to first order wherever else the geometry is drawn, just as
  a contradiction does, and `diagnose()` named it conflicting before the first
  solve. Now `Sketch::diagnose`, `Sketch::status`, `WhatIf::would_add`, their 3D
  counterparts and `diagnose_assembly`, `assembly_status` and
  `AssemblyWhatIf::would_add` solve, on a copy, every connected component that
  reads as conflicting where it stands (with the candidate added, for a what-if),
  and read it where that solve leaves it: at its solution when it solves, where
  it was drawn when it does not. A real conflict is still named before the
  host's solve; it costs one failed solve of its component more. Whether a
  constraint is met is read where the geometry stands, so a sketch not solved
  yet shows `Unmet`, not `Conflicting`. Drawn off its solution, 8 of the 479
  cases of the 2D corpus that are not conflicts read as conflicting, and 8, 45
  and 300 of the 373 of the assembly corpus at three sizes of drift; none does
  now. On solved geometry, 43 of 28 118 what-if answers of the 2D corpus said
  `Conflicting` for a constraint a solve meets on another branch (a chain of
  circles folded onto itself): they are `Redundant` now. The free functions
  `diagnosis::diagnose` and `space3d::diagnosis::diagnose` still give the
  first-order answer at the parameters given.
- **A tangency at a point the coincidences put on the circle is solved there.**
  A line whose end is one with a point on the circle (`Coincident` with a point
  that has `PointOnCircle`, through any chain of coincidences) is now tangent at
  that point by the equation that is regular at its root, as one whose end is put
  on the circle itself already was. Before, the contact landed up to 4e-6 off at
  the default tolerance and each solve after moved it again. The tangency to a
  line of no length is still in every parameter, as that line's other relations
  are (its Jacobian had a term in the centre, which the debug build's check of the
  Jacobian took for a defect). Both found by the property tests.
- **A 2D solve that ends with a line shrunk to no length, or a circle or arc to no
  radius, has failed** (`SolveStatus::Stalled`), as a 3D solve has: a line of no
  length meets any angle and a circle of no radius any tangency, and neither is
  the geometry that was drawn. What it moved is put back, component by component,
  unless the options keep the last iterate; a dimension still to walk to stays to
  be walked. Geometry drawn of no size does not count, nor does a piece of an
  offset that comes to nothing as its curve bends (still `BranchFlip`), nor a place
  a walk passes on its way (a width through zero). Before, two lines drawn square
  to each other and asked to be parallel came out as two points, `Converged`. In
  the test suite: a circle driven to a point now fails, a free outline does not
  give up its rounded corners to meet an offset further in than they are round,
  and 4 of the corpus's 6 585 dimension round trips are refused.
- **The `serde` feature brings `serde_json`** (with `float_roundtrip`), for the
  files of `gcs::interchange`. A sketch that has a dimension still to walk to
  stores that with it (`pending`, left out when there is none), so one read back
  goes on as the one written would.
- **The crate is called `gcs`**, and so is its library path. It is a project of its
  own: no other code base is named in it. A host that keeps its import paths can
  depend on it under the name it had, with `package = "gcs"`. The licence texts
  name The cad-rs Contributors.
- **`SpacePointRef::OnWorkplane`**, a point of the sketch on a workplane, is a
  variant more. It is a point of no entity of the 3D sketch: `entity()` is the
  entity of the plane's sketch, `SpaceConstraint::references` leaves it out, and
  `param_indices` and `point_coords` panic for it (`SpaceSketch::point_position`
  has its place). Of a 3D sketch with workplanes, `topology_revision` counts theirs
  too, and `drift_free_params` drifts their parameters after its own.
- **The diagnosis names what was added last.** Of several constraints that repeat or
  contradict each other, `redundant` and `conflicting` name one, and which was the
  choice of a pivot: by the sizes of the rows, as often the first as the last. It is
  the one that was added last now, unless it hardly takes part: where one group had
  one constraint named, that was the last of the group in 60% of the diagnoses of the
  test suite, and is in 96%. `dependency_groups` can be other combinations of the
  same relations. `would_add()` says what the diagnosis would, so of a system that has
  a conflict or a repetition already some verdicts are other ones (153 of 36 591). The
  rank, the degrees of freedom, `status()` and `conflicts()` are as they were.
- **`rigid3d::ConstraintKind::bodies` is an iterator**, and
  `Constraint::component1` an `Option`: a `Drive`, a `Gear`, a `Rack` and a
  `Limit` name joints and no body. `ConstraintSystem::bodies_of(index)` follows
  them to the bodies of those. `ConstraintKind` and `ConstraintType` have `Joint`,
  `Drive`, `Gear`, `Rack`, `Limit` and `Mate`, `AssemblyError` has
  `NoSuchCoordinate`, `NoTeeth`, `NoRange` and `NoSuchMate`.
- **The 2D enums have new variants and `Entity` a new field.**
  `EntityKind::{Contact, Ellipse, EllipseArc, Spline, Variable, Offset}`, `PointRef::{OnCurve,
  MajorEnd, MinorEnd, Control, SplineStart, SplineEnd}`,
  `Constraint::{TangentAt, NormalAt, AngleAt, EqualCurvatureAt, CurveLength,
  MajorRadius, MinorRadius, EqualMajorRadius,
  EqualMinorRadius, PointLineDistance, PointCircleDistance,
  CircleLineDistance, CircleCircleDistance, HorizontalPoints, VerticalPoints,
  LineAngle, Collinear, EqualAngle, LengthRatio, BetweenEnds,
  VariableValue, Copy, Rigid, Offset}`, `Measure::{MajorRadius, MinorRadius, Start,
  End, Value, Distance}`, `SketchError::{ContactWithoutCurve,
  DifferentCurves, SplineDefect, Misfit, OffsetWithoutCurve}`,
  `Entity::on` (the curve of a contact) and `Entity::spline` (the degree,
  knots and weights of one): an exhaustive match has arms to add, a struct
  literal of `Entity` two fields (`Entity::new` is unchanged). A sketch stored
  without them reads back. `EntityKind::param_count` of a spline is zero;
  `Entity::param_count` knows how many it has. Every solve of a sketch that
  could be drawn before is bitwise what it was.
- **`Constraint::equation_count` takes the entities** (2D): a copy has as many
  equations as the entity has parameters.
- **A dimension a solve cannot reach in one go is walked there**
  (`Sketch::solve`, `SpaceSketch::solve` and their `_with` forms). A solve
  that stalls, runs out of iterations or lands on another branch, and has
  a dimension changed by `set_constraint_value` since the last solve that
  arrived, now walks that change from the value the last solve met to the
  value asked for — halving a step that fails, down to a thirty-second of
  the whole change — instead of reporting the one failed attempt. A solve
  that arrives in one go is untouched, down to the last bit and the
  iteration count, so nothing that solved before solves differently.
  Three things follow for a solve that did not arrive:
  - A change that passes through a configuration with no side to it — a
    rectangle driven through zero width, a linkage through straight — is
    walked through it and reported as `Converged`, where it used to come
    out mirrored and be reported as `BranchFlip`. The geometry is the one
    the direct solve produced before (measured, to within 1e-6, on 102 such
    cases in the 2D corpus); it is the status that changes.
  - A change nothing can reach leaves the values the host asked for, the
    geometry at the furthest configuration the walk reached, and the
    status the direct solve ended with, with `converged` `false`.
  - A change that only a branch flip satisfies — two spheres tangent on
    the inside whose radii are driven past each other, which can only
    happen through the configuration where their centres coincide — is
    given back as it was found, flip and all: `BranchFlip` with
    `converged` `true`.

  A localized solve (`solve_selected`, `solve_selected_with`, and 3D's
  `solve_incremental`) does not walk a change; it solves what is selected,
  once, and still reports `BranchFlip` as before.
- **`SolveStatus` has a new variant, `BranchFlip`**, ordered between
  `ConvergedToPrecision` and `MaxIterations`: the constraints are satisfied
  but the configuration is not the one that was asked for. It is the one
  status that leaves `SolveResult::converged` `true` without being one of
  the two converged ones, so code that reads `status` rather than
  `converged` to decide whether a solve worked should take it as a success.
  Matching `SolveStatus` exhaustively now has one more arm.
- **`SolveResult` carries a new field, `satisfied_level`** (the 2D and
  3D-geometric families): the highest constraint priority level the solve
  left satisfied. It is 0 for every solve of a sketch without priorities,
  which is every sketch until one is set, and for the whole 3D-geometric
  family, which has none; `converged` is then what says whether level 0
  itself was met. Code that constructs a `SolveResult` by hand, or matches
  one exhaustively, has to name the field.
- **A solve that does not converge now puts back the parameters it started
  from** (2D and 3D-geometric families), per connected component: a
  component that converged keeps its solution, a failed one is left
  untouched. 0.1.0 left the last iterate in place.
  `SolveOptions { on_failure: FailurePolicy::KeepLast, .. }` restores the
  old behaviour for a call. `SolveResult::residual` is the residual of the
  state left behind.
- **`Sketch::dof()` and `SpaceSketch::dof()` are rank-based** — the same
  number `diagnose().dof` reports — and so is the `dof` field of
  `DofReport` / `SpaceDofReport`. Redundant equations no longer drive the
  value negative; over-constraint is read from `diagnose()`. The former
  count (free parameters − equations) is `structural_dof_estimate()` and
  the new `structural_dof` report field.
- **A free cylinder reports 5 degrees of freedom, not 7.** The 3D diagnosis
  discounts the two representation freedoms of the cylinder storage (axis
  point sliding along the axis, axis direction rescaling) unless a
  constraint pins them.
- **Step control is a trust region (Powell's dogleg) instead of a halving
  line search.** 0.1.0 halved the Gauss–Newton step up to eight times,
  accepted a step that let the residual grow by a relative 1e-4, and took
  the last halving even when all eight had failed. Now the Gauss–Newton
  step is taken whole while it fits inside a trust radius that starts out
  unbounded, so an easy solve is unchanged; a step is kept only if it
  lowers the residual, and a rejected one shrinks the radius and bends the
  next trial toward steepest descent, at the cost of a residual evaluation
  and no new factorisation. On the 2D and assembly corpora the work is the
  same to within 0.2% (linear solves and residual evaluations counted) and
  every reported metric is identical, the large-drift branch flips
  included; the 3D corpus passes unchanged. A serial
  3D truss, where errors amplify along the chain, now converges from a
  0.05 perturbation at every length tried; it did not at 160 and 260
  points (`tests/hard_cases.rs`). The constants
  `numerics::LINE_SEARCH_RELAX` and `LINE_SEARCH_STEPS` are gone with the
  line search.
- **A model far from the origin solves.** The tolerance is an absolute
  number (1e-10 by default), and a coordinate of a billion is only stored
  to about 1e-7: no equation on it can be met to 1e-10. Such a solve used
  to end as `Stalled` and put the geometry back. Now each equation is
  weighed by what its own numbers resolve: it is held to the tolerance or
  to four rounding units of the terms it is computed from
  (`numerics::PRECISION_ULPS`), whichever is larger, and the least-squares
  step works in those units, so the rounding of an equation on large
  coordinates is not traded against one that is exact. A solve that ends
  this way reports the new status `SolveStatus::ConvergedToPrecision`,
  counts as converged, and returns a `residual` that can be above the
  tolerance. Near the origin every weight is one and nothing changes: the
  2D corpus is identical. The assembly corpus, which asks for 1e-12 at
  coordinates of some tens, is within reach of the allowance: its worst
  round-trip drift went from 1.0e-13 to 1.6e-13. A contradiction is still
  a failed solve wherever it is larger than that rounding
  (`tests/scale.rs`).
- **The 2D angular relations and equal length are lengths, at any size.**
  `Parallel`, `Perpendicular` and `Angle` were the cross product, the dot
  product and `sin·dot − cos·cross` of the two line vectors, and
  `EqualLength` the difference of the squared lengths: all products of two
  lengths, while every other 2D equation is a length. On small geometry
  they fell under the tolerance before they held (a triangle 1e-5 across
  came back `Converged` with a corner 0.12% of its size out of place; at
  1e-6 with a tolerance of 1e-16 it never converged), and on large geometry
  they dwarfed the rest. Now the three angular relations are stated on the
  unit directions (`sin θ`, `cos θ`, `sin(angle − θ)`) times the geometric
  mean of the two lengths, and equal length is `|d1| − |d2|`. The solution
  sets are the same (an `Angle` is still also met at `angle + π`); the
  residual values, and so a solve's path, are not. The 3D
  `EqualLineLength` gets the same change (at 1e-8 across it used to report
  converged with the line 10% short); the other 3D angular relations were
  already normalised. The same triangle now solves to within 2e-15 of its
  size from 1e-6 to 1e6 across (`tests/scale.rs`). Every metric of the 2D
  and assembly corpora is unchanged; the 3D corpus passes.
- **A 2D component smaller than one unit is held to the tolerance in
  proportion to its size.** The tolerance is an absolute number, and a
  component with freedom left gets no convergence polish, so a small one
  used to stop as soon as its equations were within 1e-10 model units: a
  triangle 1e-4 across, free to turn, was left with its lengths 2.7e-8 of
  its size out, against 7e-16 at unit size. Now the residual of a 2D
  component is measured in units of its size — the larger side of the box
  around the entities its constraints refer to — when that is below one,
  and the same triangle comes back to within 1.4e-15 of its size, in three
  iterations, at every size from 1e-8 to 1e3 (`tests/scale.rs`). A
  component one unit across or larger keeps the absolute tolerance, and
  the four rounding units of its numbers still bound it (so the 2D corpus
  is unchanged, metrics included). The reported `residual` stays in model
  units; with a small component it is accordingly smaller than the
  tolerance. The 3D-geometric family mixes lengths with pure numbers (its
  angular relations are normalised), and the rigid-pose family lengths
  with angles, so both keep the absolute tolerance.
- **The 2D diagnosis tells a conflict from a redundancy on small geometry.**
  Its thresholds were relative to the largest residual of a component but
  never below an absolute floor of one, so on a triangle 1e-6 across a
  distance asking for 0.2% more than the triangle has came back as
  `partially_redundant` rather than `conflicting`. The floor is now the
  size of the component when that is below one (the same unit the solve
  uses). The case is now right at every size from 1e-6 to 1e3 and at up
  to a billion sizes from the origin (`tests/scale.rs`); the corpora are
  unchanged.
- **An ill-conditioned step is taken by QR, not by the normal equations.**
  The Gauss–Newton step solves `(JᵀJ + λI)·h = −Jᵀf`, which squares the
  condition number, and the fixed `λ = 1e-10`
  (`PoseSolveOptions::lm_lambda`) sets the step in any direction whose
  squared singular value is near it. On a needle-thin triangle (`C` 2 from
  `A` and `1 + δ` from `B`, `A` and `B` 1 apart) that direction is the one
  off the line, and at a tight tolerance `δ = 1e-12` ran out of iterations
  where Newton with an exact solve converges in a dozen. Now, when the
  smallest pivot of the factored normal equations is below `1e-8` of the
  largest (rank deficiency, or half the digits lost), the step is the
  minimum-norm least-squares solution of a column-pivoted QR of `J`,
  truncated at a rank where the remaining column norm falls to `1e-12`
  of the largest (a complete orthogonal decomposition, as LAPACK's
  `xGELSY`): nothing is squared, and no ridge enters. The needle now
  converges at `δ = 1e-12` and `1e-14` to the rounding limit of its
  geometry (`tests/hard_cases.rs`). The QR path is taken on 0.4% of the 2D
  corpus's steps and 0.04% of the assembly corpus's; every other step is
  bitwise what it was, the corpus metrics are unchanged, and the
  benchmarks are level. (QR on every step was tried too: it is 4–6 times
  the arithmetic, and made the solves 13% slower at 18 parameters and up
  to 4 times at 780.) `lm_lambda` therefore only regularises
  well-conditioned steps; the 2D and 3D-geometric step has since dropped
  its `λ` altogether (see Fixed: a tangency at a tight tolerance).
- `SolveStatus` has the new variant `ConvergedToPrecision`, between
  `Converged` and `MaxIterations`; a `match` over the statuses needs an arm
  for it. The same status is how a tolerance below what double precision
  holds at all (1e-18 at unit scale, say) now ends, instead of failing.
- **A system that cannot be solved ends as `Stalled`, and soon.** A
  conflict used to wander near its least-squares compromise until the
  iteration limit and report `MaxIterations`. It now stops when no step of
  any length lowers the residual. `MaxIterations` is left for a solve that
  was still making progress when it ran out.
- **Unsatisfied equations with no free parameter are no longer "converged".**
  A component whose parameters are all fixed used to report
  `converged = true` whatever its residual. It now reports
  `converged = false` and `Stalled` when its equations do not hold.
- **The rigid-pose solve runs on the shared Newton core**, with the step
  control of the other families.
  `ConstraintSolver::solve` and `solve_from` now solve every connected
  cluster on its own (as `solve_components` always did) instead of the
  whole system at once: `success` means every cluster's own residual norm
  is below the tolerance, and `iterations` is the sum over clusters.
- **A body pinned in full by a `Fixed` constraint is grounded.** When the
  constraint gives both position and orientation, the body is placed at
  exactly that pose and is no longer solved for; a warm start that has it
  elsewhere is corrected, not iterated. Parts mated only to the ground no
  longer couple with one another. Results change slightly for the better:
  on the assembly corpus the worst round-trip drift went from 1.2e-7 to
  1.0e-13, and the nine configurations that flipped branch after a large
  perturbation no longer do. A translation-only `Fixed` is an ordinary
  equation as before.
- **The rigid-pose `Constraint` is `{ id, kind }`**, where `kind` is the new
  `ConstraintKind` enum and carries exactly the data its kind needs. The
  struct of optional fields is gone (`constraint_type`, `component1`,
  `point1`, `component2`, `point2`, `distance`, `angle`,
  `fixed_orientation`, `dir1`, `dir2`, `lock_translation`,
  `lock_rotation`), and with it the directions that were stored in fields
  named `point`. The constructors (`Constraint::fixed`, `coincident`,
  `parallel`, …) keep their signatures, so code that builds constraints
  with them needs no change. Code that read the fields calls
  `constraint_type()`, `component1()` or `component2()`, or matches on
  `kind`. Results are the same to the last bit.
- **A rigid-pose solve that does not converge puts the bodies back too.**
  The bodies of a cluster that fails are returned where the solve started
  (the warm start, or the seed for `solve`), while clusters that converged
  keep their solution; grounded bodies stay at their fixed pose. It used to
  return the last iterate, a least-squares compromise.
  `PoseSolveOptions { on_failure: FailurePolicy::KeepLast, .. }` restores
  that. `PoseSolveResult::error` is the error of the poses returned.
- The rigid-pose options type is `rigid3d::PoseSolveOptions`. The old name
  `rigid3d::SolveOptions` remains as a deprecated alias: it was easy to
  confuse with `gcs::SolveOptions`, the options of the other two
  families. It has a new field, `on_failure`, and `PoseSolveResult` a new
  field, `status` (code that builds either by naming every field needs
  them).
- **A `Parallel` mate is two equations and a `Concentric` mate four**, the
  number of freedoms each removes. They were three and six: the cross
  product of two directions has three components but only two of them
  independent. Solved poses agree with the old ones to within the
  tolerance, not to the last bit, and iteration counts can differ. The
  residual norm of a given pose is the same in both forms.
- `solver::solve`, `solver::solve_components`, `space3d::solver::solve_space`,
  `space3d::solver::solve_components` and `numerics::newton_solve` take the
  parameters as `&mut [f64]` instead of `&mut Vec<f64>`.
- `Sketch::add_constraint`, `SpaceSketch::add_constraint` and
  `rigid3d::ConstraintSystem::add_constraint` return the index of the new
  constraint instead of nothing. Code that used the call as the last
  expression of a `()` block or closure needs a semicolon.
- `rigid3d::ConstraintSystem` has private fields besides `constraints` and
  `num_components`, so it can no longer be built with a struct literal:
  use `ConstraintSystem::with_components`. `max_dof` leaves out
  removed components.
- `components`, `diagnose`, `mobility` and the DOF accounts of `Sketch` and
  `SpaceSketch` ignore suppressed and removed constraints.
- `SolveResult` has a new public field `status`, and `DofReport` /
  `SpaceDofReport` have new fields `rank` and `structural_dof` (code that
  builds these structs by literal needs the new fields).
- `numerics::newton_solve_with_jacobian` is crate-private. It took a
  crate-private argument type and could not be called from outside.
- `space3d::diagnosis::SpaceDiagnosis` is a type alias of `Diagnosis` (the
  fields were already the same; serialized key order now follows
  `Diagnosis`), and the 3D threshold constants are re-exports of the 2D
  ones.
- **A 2D solve eliminates the trivial equations first.** A coincidence, a
  fixed point or an axis distance between stored points (not the derived
  ends of an arc), a horizontal or vertical line, equal radii, concentric
  circles, a radius and a diameter each say that one parameter is another
  plus a constant, or a value. Each component now groups its parameters
  into classes by those equations (a union–find with offsets), puts every
  member where its class says — a known class at its value, an unknown one
  at the mean of what its members say, which is the nearest point where
  those equations hold — and iterates only on the remaining equations,
  with one column per class still unknown. An equation that would close a
  cycle of such equations, or join two known classes, is not eliminated:
  it stays an ordinary equation, so a consistent duplicate holds to
  rounding and a contradiction leaves a residual nothing can move. If the
  reduced solve does not converge, the component is put back and solved
  over every parameter as before, so a failing solve ends exactly as it
  used to. The diagnosis still reads the full system and names every
  constraint. On the 2D corpus this removes 88% of the unknowns (46 223 →
  5 371; per case the median is 86%, and the angle family, which has no
  such equations, 0%). What a host sees: a solve takes fewer iterations
  (the corpus's well-constrained cases 5 020 → 2 825 from where they were
  drawn), geometry those equations tie together ends exactly equal rather
  than equal to the tolerance, and the solution picked from a distant
  start changes — on the corpus's large-drift probe, 71 of 256 re-solves
  came back on another branch (mostly mirrored rectangles) and now 5 do,
  and the worst small-drift round trip went from 1.59e-4 to 6.79e-5. An
  under-constrained sketch can settle in a slightly different place: on
  open distance chains up to 1.6e-3 from where it used to after a drift of
  0.05, and moving 2–9% less from its start after a drift of 3. A
  coordinate that is not a number is still reported `Diverged` (the
  elimination is skipped, rather than mending it). The 3D and rigid-pose
  families are unchanged.
- **A component that falls into blocks is solved one block after the
  other** (2D and 3D-geometric; `src/structure.rs`). What a component's
  solve iterates on (after the elimination above) is matched equation to
  unknown (Hopcroft–Karp) and split into its Dulmage–Mendelsohn parts: an
  over-determined part, solved first; the square part, cut into its
  strongly connected blocks (Tarjan) and solved in the order they depend on
  each other, each block for its own unknowns with those before it held;
  an under-determined part, solved last for the smallest change. A square
  block of up to three unknowns is solved by plain Newton steps on its
  dense Jacobian from where it stands, larger ones by the general loop; a
  block that does not converge sends the component back to where it
  started and to the solve of the whole system, so a failing solve ends as
  before. The layout of every block is kept with the component's plan.
  What a host sees: a serial 3D truss perturbed by 0.2 now comes back to
  where it was drawn at every length tried (it landed on configurations
  3–72 units away from 20 points on and did not converge at 200 and 260,
  taking up to 27 s; now at most 2 ms). On the 2D corpus the large-drift
  branch flips go from 5 to 3 and the worst large drift from 9.0 to 4.5;
  but two chains of tangent circles drawn with the wrong spacing
  (`circle-chain-k7`, `-k8`), which must move a long way, now settle with
  some circles on the far side of their neighbour — the solution nearer to
  where each circle was drawn (total displacement 4.2 instead of 6.0 and
  9.6), where solving everything at once had kept the chain in order.
  `SolveResult::iterations` is the sum over the blocks, so it can exceed
  `max_iterations`, which bounds each block's loop. Assemblies are never
  split (their equations outnumber their freedoms structurally), and
  neither is a braced 3D truss.

- **Constraint priorities, so a sketch can carry a wish** —
  `Sketch::set_constraint_priority(index, level)` and
  `constraint_priority(index)`. Level 0, the default, is a constraint that
  has to be satisfied; a higher level gives way to every level below it. A
  solve takes the levels in turn — level 0 on its own, then each level
  added to the ones below, each starting from the solution of the last —
  and stops at the first level it cannot meet, leaving that level and
  everything above it out and the geometry where the level below put it.
  `SolveResult::satisfied_level` is the highest level that was met, so a
  sketch can ask for something that may not be possible without its solve
  failing. Levels need not be consecutive; a suppressed or removed
  constraint keeps its level and takes no part; and a level that cannot be
  met puts back the level below whatever `FailurePolicy` says, since not
  meeting a wish is not a failed solve. A drag does not read levels: while
  one runs, every active constraint is kept.
- **A drag will not turn the geometry inside out** — the chirality guard,
  over all three families. Each constraint that has a side to be on
  contributes a signed, scale-free quantity — which side of its line a
  circle is tangent on, whether an angle's line runs along the angle or
  against it (read against the value the geometry was solved for), which
  way round a line a
  horizontal constraint holds, which of two internally tangent circles is
  inside, which way a mated axis points — and the signs of those are the
  signature of the configuration. A drag takes the signature of the
  configuration it starts from and holds every frame to it: a step that
  would turn one over is tried again at half the length, up to ten tries,
  and when even the shortest step crosses, the frame puts back the last
  configuration on this side and reports `SolveStatus::BranchFlip`. The constraints are satisfied
  throughout, so such a frame is still `converged`; what it says is that
  the cursor was not followed all the way. A solve (2D, 3D-geometric and
  the rigid-pose family) compares the signature before and after and
  reports the same status when a dimension change came out on another
  branch, keeping the solution it found: a dimension driven to the other
  side of zero mirrors the sketch and now says so.

  What a signature does not cover, and why: two solutions with no
  constraint of their own to tell them apart — a four-bar linkage's elbow,
  which turns over as the linkage straightens. Measured on the scripted
  drags, crossing it is a perfectly continuous motion (the geometry moves
  0.38 times the cursor's own travel in that frame, against a median of
  2.0), so no continuity test separates it either. A drag keeps off it by
  not crossing the edge of what its handles can reach (below, under
  Added).
### Added

- **C and WebAssembly bindings** (`bindings/c`, `bindings/wasm`, members of the
  workspace) over `gcs::interchange::request`: a JSON request (a solve with its
  call, or a diagnosis) in, a JSON answer out (the outcome and the system after,
  or the diagnosis and the status), an error with a message for what cannot be
  answered. The C library exports `gcs_request` and `gcs_free` (`gcs.h`); a panic
  is answered as an error rather than unwound into the host. The WebAssembly one
  exports `request`, with the TypeScript types `wasm-bindgen` makes, and is run in
  Node by `bindings/wasm/test.mjs` (2.3 MB of WebAssembly, release build).
- **Examples** (`examples/`): a 2D sketch dimensioned, changed and diagnosed; a drag;
  a 3D sketch with a workplane; a four-bar assembly driven a whole turn; a solve
  logged and replayed. `cargo test` builds them.
- **Systems in files, and solves to replay** (`serde` feature).
  `gcs::interchange`: a document holds one system of one family (`Model`: a 2D
  sketch, a 3D sketch with its workplanes, or an assembly with its poses) as JSON
  with a format name and a version; a solve log (`SolveLog`) holds the system as it
  was, the call that was made (`Call`: a solve, a localized or an incremental one,
  a solve of poses, with its options) and what came of it (`Outcome`).
  `SolveLog::sketch`, `space` and `assembly` make the call and log it;
  `SolveLog::replay` makes it again on a copy, and `Outcome::same` says whether
  it came out the same, to the last bit. The tool `gcs-replay` does that for log
  files and prints a diagnosis of the system (`cargo install gcs --features
  serde`). Numbers are written to the last bit and read back so; a system with a
  number that is not finite is not written (`Error::NotFinite`), and a file of
  another version is not read (`Error::Version`). Every case of the 2D corpus, and
  again after a dimension is changed, and of the assembly corpus replays from its
  log bit for bit. (`tests/interchange.rs`.)
- **Workplanes (3D geometric).** `SpaceSketch::add_workplane(origin, normal,
  x_axis)` puts a plane in space, held where it is, with a 2D `Sketch` on it that
  has all a 2D sketch has (`workplane`, `workplane_mut`; `workplanes()` with each
  plane's `origin`, `axes`, `normal` and `to_space`). A 3D constraint names a point
  of that sketch as `SpacePointRef::on(workplane, point)`, and `point_position` says
  where any point is in space. One solve: a plane no 3D constraint names a point of
  is solved by its own sketch, bit for bit as it would be alone; the 3D constraints
  and the planes they name points of are solved together, with the priorities and
  the limits of those planes, and a jump of a dimension of either walked. One
  numbering in every report (`diagnose`, `status`, `conflicts`, `components`,
  `freedoms`, `sensitivities`, `dof_analysis`, `solve_incremental`): the 3D
  constraints first, then those of each plane in turn, and the entities the same
  way; `constraint_slot` and `entity_slot` say where a number is
  (`space3d::Slot`). An entity of a plane moves in space in `freedoms()`, along the
  plane and about its normal. `remove_workplane_entity` takes the 3D constraints on
  it along, and `validate` reports a point of a plane that is not there
  (`SketchError::Misfit`). A sketch without workplanes solves and reports as it did,
  bit for bit. (`tests/workplanes.rs`.)
- **Distances between entities, mirror images in a plane, cones and tori (3D
  geometric).** `SpaceConstraint::{PointLineDistance, LineLineDistance,
  PlanePlaneDistance}` (the last two signed: along `d1 × d2`, and along the first
  plane's normal), `SymmetricPlane`, the entities `SpaceEntityKind::{Cone, Torus}`
  (`SpaceSketch::add_cone`, `add_torus`) with `PointOnCone`, `ConeAngle`,
  `PointOnTorus`, `TorusMajorRadius`, `TorusMinorRadius`, and the points
  `SpacePointRef::{ConeApex, TorusCenter}`. A cone is the half its axis points
  into. Each has an analytic Jacobian, checked against differences; a cone has six
  freedoms and a torus seven (the length their axis is stored at is no freedom);
  `freedoms()` names a cone's angle (`Measure::Angle`, new) and a torus's radii, and
  `auto_dimensions` offers them. (`tests/space3d_shapes.rs`.)
- **Assemblies on the move (rigid pose).** `rigid3d::Motion` keeps its own copy of an
  assembly and of its poses, and moves it the way the assembly itself would:
  `drive_to(&[(constraint, value)])` takes a `Drive`, or anything else with a value
  (a distance, an angle, the gap of a mate), and several together, to other values
  and the assembly along, through all that is between; `drag_to(&[(Grip, Cursor)])`
  takes a point of a body to a point, or to a line of sight (`Cursor::On`), with the
  rest as little as that takes. Each step is short enough to tell, by the constraints
  linearised at both ends (`A⁺(B − A)` has to shrink what it is applied to), that it
  is on the branch it began on. Driving a four-bar that all but folds, two of them on
  one shaft, plain warm solves came out the other way round at 8 to 36 steps a turn;
  `Motion` keeps to its own at any number of steps down to one, and stops where a
  linkage goes no further to within `1e-7` (it used to fail with nothing said). A
  parallelogram goes straight on through where it is flat, also when it stops there.
  Of 5760 drives of random linkages (four-bars, slider-cranks, Watt and Stephenson
  six-bars, RSSR and seven-bar loops in space) in 1 to 36 steps, none came out
  elsewhere or stopped short of the end, against fine plain solves; of 69 000 frames
  dragging them by a point of a coupler, none either. A four-bar: 0.1 ms a step, 0.2
  ms a frame; 100 bodies: 5 and 10 ms. Parts that nothing holds trail behind the
  hand, as on a table; limits stop a drive and a drag. (`tests/motion.rs`.)
- **A corpus of standard mechanisms** (`tests/mechanisms.rs`): the four-bar, the
  slider-crank, the oscillating slider, the Scotch yoke, the six-bars of Watt and of
  Stephenson, the five-bar, a boom with a cylinder, a Hooke joint and a double
  Cardan, the linkages of Bennett and of Sarrus, a crank and rocker in space, a
  Stewart platform, a planetary train and a rack. Each has the freedoms it really
  has and as many equations that repeat others as its loops say (all of them
  consistent, none a conflict), and moves as its formula has it: Freudenstein, the
  Hooke joint's `tan θ₂ = cos β tan θ₁`, Bennett's `tan(θ₁/2) tan(θ₂/2)`, Willis, the
  platform's legs. What cannot be put together, a loop too short to close and a
  planet half a tooth out, is a conflict.
- **Other starts for loops that do not close (rigid pose).**
  `PoseSolveOptions::restarts` says how many times a cluster that does not converge
  is started again: first from where the mates that form no loop are met, and then
  from places further and further away, the same on every run. Joints without a loop
  come together from any pose; a loop that is far from closed can stall. Of 1620
  random linkages of 5 to 20 bodies with one to six loops, from the origin or with the
  parts anywhere, 1414 are solved as before, 1507 with one restart, 1587 with five and
  1610 with twenty. None unless asked for: the solution can be another than the
  nearest, and an assembly that has none takes as many times as long to say so.
- **Mates between faces (rigid pose).** `ConstraintKind::Mate { body1, face1, body2,
  face2, relation, flipped }` (`Constraint::mate`) lays a `Face` (`Plane`,
  `Cylinder`, `Sphere`; a radius of nothing is a line or a point) to another as a
  `Relation` says: `Touch { gap }`, `Concentric` or `Angle { angle }`. The gap and
  the angle are dimensions. Put together from `Parallel` and points on planes, two
  faces a distance apart came out the wrong way round from 31% of all poses, two
  cylinders side by side could not be said (by the distance of two points, 1 of
  1000 really touched), nor a ball on a cylinder; and an `Angle` of nothing was met
  to 0.04 degrees, since it compares cosines. All 34 pairs of faces and relations
  there are, either way round, go to each other from any pose, in three iterations
  on average. `AssemblyError::NoSuchMate` goes with them. (`tests/mates.rs`, 8
  corpus cases.)
- **Limits on joints (rigid pose).** `ConstraintKind::Limit { joint, coordinate,
  min, max }` (`Constraint::limit`) keeps a coordinate of a joint in a range, either
  end of which may be infinite. It goes by the rules of the limits in a sketch: no
  equation while it is kept, so the freedoms and the diagnosis are as without it;
  a solve leaves it out first, and goes on with it in where it comes out past an end.
  An angle is in its range at any number of turns. `assembly_conflicts` names a
  limit that a drive disagrees with, and `assembly_status` says whether each is
  kept. Of 200 arms of four hinges with a range each, sent to a point they can
  reach, 199 reach it. `AssemblyError::NoRange` goes with it.
  (`tests/joint_limits.rs`)
- **Gears and racks (rigid pose).** `ConstraintKind::Gear { joint1, joint2, teeth,
  internal, phase }` turns two joints together by their teeth, and
  `ConstraintKind::Rack { pinion, slide, travel, phase }` slides one as another
  turns (`Constraint::gear`, `Constraint::rack`). A pose has no count of turns, and
  by a ratio alone a wheel with more teeth than its pinion is wrong from the first
  turn on: the mesh is the one that is nearest where a solve starts, and the angles
  are followed through its steps, so that it is right for any number of turns and
  whichever of the two is driven, also where one step takes the other round more
  than once. Where the teeth do not go together so, the rest is put in place first
  and the gear after. They go with their joints as a drive does.
  `AssemblyError::NoTeeth` goes with them. (`tests/gears.rs`, 8 corpus cases.)
- **Joints (rigid pose).** `ConstraintKind::Joint` holds a `Frame` on one body to
  one on another as a `Joint` leaves it free: `Revolute`, `Prismatic`,
  `Cylindrical`, `Ball`, `Planar`, `Universal`, `Screw { pitch }`. The Z axes run
  the same way. Put together from `Parallel` and `Concentric`, which hold either
  way round, about a third of the parts that started from any pose came out upside
  down, and a solve said it had succeeded; now none does, in one iteration for
  one joint from anywhere (two or three for the universal and the screw joint).
  `ConstraintKind::Drive` gives a `Coordinate` of a joint
  a value, `ConstraintSystem::joint_coordinate` reads it. A hinge driven by
  `Angle`, which compares cosines, turned back at a half turn; a drive goes round
  as often as it is asked to. A drive goes with its joint when that is removed, and
  says nothing while it is suppressed. (`tests/joints.rs`, 23 corpus cases.)
- **Offsets of lines, circles and arcs (2D).** `Constraint::Offset { of, is,
  distance, opposite }` keeps one at a distance from another, to the left of it
  where that is positive, and `Sketch::add_offset(&outline, distance)` draws a
  whole outline at one, with a constraint for each piece; the distance is an
  expression, so one variable moves all of it. Where the outline goes on
  smoothly (as it is drawn, or as a tangency says) the ends are said to be
  opposite, and at a corner to meet. Put together from `Parallel`, `Concentric`
  and distances, an outline with round corners had a freedom and a redundancy
  too many at each joint, took 60 to 700 iterations to another distance and came
  out on the wrong side when that changed sign; now there are none, it is one
  iteration a piece, and 0.03 ms for a rounded rectangle. What is left of a
  piece that the offset goes in further than is `SolveStatus::BranchFlip`.
  (`tests/offset.rs`, 8 corpus cases.)
- **Offsets of ellipses and splines (2D).** `EntityKind::Offset` is the curve at
  a distance from another, all along it, exactly: `Sketch::add_offset_curve(of,
  distance)`, and `add_offset` for whatever has no offset of its own kind. It
  stores the distance and where it starts and ends, which can be past the ends
  of the curve it is of, so that corners meet; `PointRef::ArcStart` and `ArcEnd`
  are its ends and a contact is a point on it, and with those go the relations at
  a point, curvature and `CurveLength` included. `Constraint::Offset` says the
  distance, and between two offsets of one curve. (Moving the control points of
  a spline instead, 32 of them, is off by up to 2.4% of the distance.)
  `Measure::Distance` and `SketchError::OffsetWithoutCurve` go with it.
- **Copies and rigid groups (2D).** `Constraint::Copy { of, is, by }` keeps an
  entity the image of another of its kind under a mirror (a line), a move (so
  many times the way from one point to another) or a turn about a point, whose
  angle is the constraint's value and can be an expression;
  `Sketch::add_copy(of, by)` draws the image and adds it. Patterns and mirrored
  halves are made of those. Either of the two can be dimensioned, dragged or
  held, and what the copy is made by can be what is found. All seven kinds of
  curve, from a ten-thousandth to ten thousand across, come out on their image
  and add no redundancy; an arc mirrored by its centre, radius and ends did.
  `Constraint::Rigid { group, shape }`, by `Sketch::add_rigid(&[entities])`,
  keeps a group the shape it has: three freedoms, and never its mirror image
  (of 200 points held by distances to the first two and turned by 2.5 radians,
  198 came out on the other side). An entity that is removed leaves its group.
  (`tests/copies.rs`, 15 corpus cases.)
- **Variables, and dimensions worked out from them (2D).**
  `Sketch::add_variable(value)` adds a number to a sketch,
  `Constraint::VariableValue { variable, value }` is its dimension, and
  `Sketch::set_constraint_expression(index, Some(expression))` makes the value
  of any dimension, of a variable's too, what an `Expr` of variables comes to:
  `Expr::var(w) / 2.0 - 1.0`, with `+`, `-`, `*`, `/`, `powi`, `sqrt` and the
  trigonometric functions, derivatives included. What is given is put in
  before anything is solved, so the solve is to the last bit the one with the
  numbers typed, and a variable used all over does not make one system of a
  drawing (of fifty rectangles with one width, the diagnosis took 520 ms with
  the width solved for, and takes 0.6). What is not given is solved for with
  the geometry: circumferences, areas, diagonals, half angles and bolt circles
  from starts off by 10 and 40%, drawn from a millionth to a million across,
  3000 of 3000, to rounding. A variable that only measures moves nothing,
  wherever it starts and whatever it is in (to about 1e-4 of the drawing).
  `conflicts()` names what gives a variable its value among the rest,
  `sensitivities()` goes on to it by the chain rule, `auto_dimensions()` and
  `what_if()` know it, and a variable can have limits and a priority
  (`tests/variables.rs`, 15 corpus cases).
- **Limits (2D).** `Sketch::set_constraint_limits(index, Some((min, max)))`
  makes a dimension one that stays in a range instead of being a value; either
  end may be infinite, so a radius is kept positive, or a point on its side of
  a line. `Constraint::BetweenEnds(contact)` keeps a contact on what is drawn
  of its line, arc or spline. A limit that is kept says nothing: it takes no
  freedom away, the diagnosis and its relatives do not count it, and the
  geometry is what it would be without it. Where a solve comes out with one
  passed, it goes on from there, each limit an equation while it is passed and
  none while it is not: of 3200 sets of ranges of distances that can be kept,
  more of them than there are freedoms, 3159 are. When the rest cannot hold
  with the limits kept the solve fails, the geometry is put back and
  `conflicts()` names the limit among the others; one that may give way gets a
  priority. The range of an angle holds at any turn of it. A drag stops at a
  limit and slides along it, into a corner of several, and comes away with a
  cursor that turns back; letting go moves nothing (`tests/limits.rs`).
- **B-splines, and joints without a jump in curvature (2D).**
  `Sketch::add_spline(degree, control_points)` adds one from the first control
  point to the last, `add_nurbs(Spline { degree, knots, weights }, …)` one
  with knots and weights of its own. The control points are what a solve moves
  (`PointRef::Control { spline, index }`, which a drag takes hold of); knots
  and weights are data. The curve is one like the others:
  `PointRef::SplineStart` and `SplineEnd` are on it and have its direction,
  contacts slide along it, and `TangentAt`, `NormalAt`, `AngleAt` and
  `CurveLength` take it. With a contact whose parameter is held it is bent
  through a given point. `Constraint::EqualCurvatureAt { a, b }`, with a
  coincidence and a `TangentAt`, joins two splines, or a spline and an arc, an
  ellipse or a line, smoothly to the second order; of 4000 such joints drawn
  with the spline bending any way, all were solved, in at most 16 iterations
  (18 with the spline turned round at the joint, as `BranchFlip`).
  A closed spline is one whose first and last control points are coincident
  (`tests/splines.rs`, 19 corpus cases).
- **Distances from lines and circles, alignment, ratios and equal angles
  (2D).**
  - `PointLineDistance { point, line, distance }`, positive with the point on
    the line's left. The sign puts the point on its side whatever side it was
    drawn on: of 500 zigzags drawn 1.5 off, none came out with a point on the
    wrong side, against 235 with the distance taken as a size.
  - `PointCircleDistance { point, circle, distance }`, positive outside;
    `CircleLineDistance { circle, line, left, distance }` and
    `CircleCircleDistance { c1, c2, external, distance }`, the gap between the
    two (at zero they are tangent; `left: true` is the tangency to a line that
    `Tangent` does not have).
  - `HorizontalPoints` and `VerticalPoints` between any two points,
    `LineAngle { line, angle_rad }` from +X, `Collinear(l1, l2)`,
    `EqualAngle { l1, l2, l3, l4 }` (with one line twice, a bisector),
    `LengthRatio { l1, l2, ratio }`.
  - `Midpoint` takes an arc of a circle for its line: halfway along it, on it.

  They are dimensions and relations like the others: measured, walked,
  guarded against turning round, known to the diagnosis and its relatives
  (`tests/vocabulary.rs`, 30 corpus cases).
- **The length of a curve between two of its points (2D).**
  `Constraint::CurveLength { from, to, length }`, with the points of
  `TangentAt`: an arc's length is from its `ArcStart` to its `ArcEnd`, that of
  a piece of it from an end to a contact, or between contacts. It is measured
  the way the curve's parameter grows, and round a circle or an ellipse it is
  less than once round, so changing the length of an arc keeps the arc on its
  side. An ellipse is integrated to rounding (ten-point Gauss–Legendre,
  halved until that changes nothing), and the derivatives over the same
  nodes. Points of two curves are reported by `validate()`
  (`SketchError::DifferentCurves`).
- **Ellipses and elliptical arcs (2D).** `Sketch::add_ellipse(centre,
  major_end, minor_radius)` and `add_ellipse_arc(…, start, end)`, the last
  two in the parameter STEP and the modelling kernels trim ellipses by. An
  ellipse stores its centre, the end of its major axis and its minor radius,
  so the axis is turned by holding or dragging a point
  (`PointRef::MajorEnd`; `MinorEnd` is derived). Dimensions `MajorRadius` and
  `MinorRadius`, relations `EqualMajorRadius` and `EqualMinorRadius`;
  `Concentric`, `PointRef::Center` and `ArcStart` / `ArcEnd` take ellipses
  too. Everything else goes by a contact or an end, with the relations at a
  point every curve has: a point on an ellipse, a line tangent to it, an
  elliptical arc running smoothly into a line. Nothing keeps the minor radius
  the smaller one, and a dimension may take an ellipse through being a
  circle. Status, freedoms, conflicts, what-if, automatic dimensions,
  sensitivities and drags know ellipses (`tests/ellipses.rs`, 39 corpus
  cases). Foci are not points of the sketch yet.
- **Contacts, and curves tangent, normal or at an angle at a point (2D).**
  `Sketch::add_contact(curve, near)` adds a point that lives on a line, a
  circle or an arc (`EntityKind::Contact`, one parameter: where on the
  curve), and `PointRef::OnCurve` refers to it wherever a point is wanted.
  `Constraint::TangentAt`, `NormalAt` and `AngleAt` relate the directions two
  curves have at a point of each: a contact, or an end of a line or an arc.
  A line leaving an arc smoothly, or two arcs joined end to end, takes a
  coincidence and a `TangentAt` and no contact; constraints that share a
  contact share the place where it happens. Stated at a shared point a
  tangency is a simple root: two arcs joined end to end come out tangent to
  rounding in 3 iterations, where a common end and `ArcArcTangent`, a double
  root, take 8 to 12 and leave the centre 4e-6 off (`tests/contacts.rs`).
  The sense the curves are drawn with is kept (`BranchFlip` otherwise). A
  contact may pass the ends of its curve, onto the line or circle it is cut
  from; `Sketch::is_contact_between_ends` tells. Removing a curve removes
  its contacts. Status, freedoms, conflicts, what-if, automatic dimensions
  and sensitivities know contacts; a drag takes hold of a point coincident
  with one, not of the contact (as with an arc's ends).
- **A drag stops at the edge of what it can reach, and slides along it**
  (`Sketch::drag_to`). Where a dragged point loses a direction of motion —
  a two-link arm pulled straight, a four-bar linkage at a dead point — the
  geometry can come off that edge on either side, and nothing in the
  constraints says which. A frame no longer walks through it: it stops a
  little short (on the fixtures, within 2e-4 of the furthest the point
  can go on a drawing about ten across, once it has had a few frames to
  get there; a single frame that jumps far out of reach ends up to 2e-3
  short on a linkage, 0.14 on a chain of circles), follows a cursor that moves round
  outside along the edge without folding the linkage, and bends back the
  way it came when the cursor returns inside. Such frames report `reached`
  false with the status of their solves (`Converged`); nothing new is
  reported. Drags that stay within reach track and come back to the same
  digits as before.

  Measured on drags pulled out of reach, before and after: the four-bar
  pulled out and back along a line flipped its elbow once and came back
  4.97 from where it started (now no flip, 1e-12), and froze 2e-2 to 6e-2
  short of its dead point for six frames before crossing it (now within
  3e-5 of the nearest point of its arc, every frame); pulled far away in a
  single frame it turned over in four directions out of five (now none);
  a two-link arm dragged once round a circle outside its reach turned over
  five times (now none, within 1.6e-4 of the nearest configuration); an
  arm or a chain of circles pulled straight and let back stayed straight,
  1.24 and 1.31 from cursors they could reach (now they bend back — the
  first frame back inside arriving one frame late, 2.7e-8 short).

  The predictor now works direction by direction over the handle map (how
  far each free motion moves the handles), as a trust region: each
  singular direction's share of the step is damped by how badly it is
  conditioned; a substep after which a direction's motion has turned round
  — a fold crossed — is refused and tried shorter; and near the edge the
  step is corrected so that, to first order, no direction loses more of
  its mobility, which is what turns an arm sliding along its reach as a
  whole instead of folding it at the elbow. Frames within reach cost what
  they did or less, since the handle map a frame ends on is kept for the
  next (medians of three rounds: the rectangle corner 0.017 → 0.014 ms,
  the chain of circles 0.037 → 0.034 ms). A drag's first frame has no map
  kept and pays for one more: on 200 entities in one component the 99th
  percentile goes from 19.6 to 35.0 ms (the median, 17.2 → 19.7, is within
  the spread of the rounds). A frame at the edge of reach costs more (the
  four-bar pulled out: 0.021 → 0.067 ms).
- **Weights for dragging** — `Sketch::set_entity_weight(id, weight)` and
  `entity_weight(id)`. A drag moves the geometry so that
  `Σ (weight · distance)²` over the entities is as small as it can be
  while the cursor is followed and the constraints hold, so an entity of
  twice the weight moves a quarter as far for the same gain: this is what
  a host marks an external reference with (heavy: everything else gives
  first) or geometry just drawn (light: it absorbs the motion). Default
  one; a weight that is not positive and finite is refused. It is neither
  a hold nor a constraint — only `fix_param` stops a parameter moving —
  and `solve()` does not read it, so the solutions of a sketch are
  unchanged by it. Measured on a rigid triangle dragged by its apex, where
  what stays free is the rotation about the apex: uniform weights
  translate it and both base points travel the one unit the apex did,
  while at four times the weight one base point gives 0.50 and the other
  1.81.

- **Drag sessions** — `Sketch::begin_drag(handles)`, `drag_to(&drag,
  cursors)` (and `drag_to_with`), `end_drag(drag)` (and `end_drag_with`),
  with `Drag`, `DragFrame` and the module `drag`. The cursor is a soft
  target, not a constraint: a frame takes the shortest motion among those
  the constraints leave free (the null space of the Jacobian at the
  current configuration) that brings the dragged points as near their
  cursors as those motions allow, and then re-solves the components the
  drag touches so the hard constraints are met exactly. A frame walks that
  predictor–corrector pair until the cursors are reached or the walk stops
  gaining; a substep whose solve does not converge never happened. Several
  handles may be dragged at once, a point no constraint touches follows
  its cursor exactly, a point the constraints hold does not move and costs
  no solve, and the state of the session lives in the sketch, so the token
  borrows nothing and a drag may be diagnosed while it runs.
  `DragFrame::reached` tells a cursor that was reached from one the
  constraints cannot reach — the geometry is then at the nearest
  configuration the frame found, with the constraints still met, rather
  than deformed toward the cursor.

  What this is instead of: pinning the dragged point at the cursor with a
  temporary `Fixed` adds two equations, so a sketch with fewer free
  motions than that cannot be dragged at all (a one-degree-of-freedom
  four-bar linkage: 95 of 97 frames did not converge); writing the cursor
  into the point's parameters and re-solving converges but does not track
  the cursor (the handle stayed 0.42 away on a rectangle, 1.8 to 3.5 on
  the linkage) and leaves a closed drag loop in another configuration
  (0.40 on the rectangle, 2.81 when dragged out of reach, and 47
  chirality flips). With the API, the same scripted drags track to 3e-10,
  come back to their configuration (2.8e-10 where the handle determines
  it), and flip only where the cursor asks for the mirror image.
  `tests/drag.rs` holds the drags and `report_drag_frames` the comparison.
- `Sketch::status()`, `SpaceSketch::status()`, `rigid3d::assembly_status()`
  and the module `status`: one state per entity
  (`EntityStatus`: well-defined, under-defined, over-defined, unsolved,
  conflicting — the most serious that applies; `None` for a removed
  entity) and per constraint (`ConstraintStatus`: met, redundant,
  partially redundant, unmet, conflicting, inactive), with the degrees of
  freedom and the dependency groups (`Status`). It is built from
  `diagnose()` and `mobility()`: every member of a conflicting dependency
  group is conflicting, not only the representative
  `Diagnosis::conflicting` names; a constraint is redundant only if it
  could go alone without the rank of its component dropping — tested
  constraint by constraint, since dependent rows are not enough (two point
  coincidences pinning a rigid body share the distance along their line,
  yet neither can go); an entity
  takes the most serious state of the constraints on it, and is
  under-defined if one of its free parameters can move. "Unmet" is judged
  as a solve judges convergence (the tolerance in the units of the
  component and the precision of its numbers), and only in a component
  that is not at a solution. Every entity of the 2D corpus (13 075, in 320
  cases) reports the state its case's construction says it should
  (`entity_statuses_match_the_labels` in `tests/corpus.rs`). In 3D an
  entity is under-defined only by a physical motion: the null space is
  taken over the effective columns that leave out a plane's normal length,
  and a cylinder's own gauge directions (its axis point sliding along the
  axis, the axis rescaled) are taken out before a motion counts; a plane
  pinned by a normal and a point, and a cylinder through five held points,
  are well-defined. The 3D corpus's conflict, redundancy and DOF cases
  check the states too. For an assembly the entities are the bodies and
  the constraints are indexed by slot; every body of the assembly corpus
  (4 749, in 333 cases) reports the state its case's construction says
  (`body_statuses_match_the_labels`). In 2D a constraint that could go
  without lowering the rank is also tested at a witness configuration —
  the free geometry moved off by a fixed pseudo-random amount (a tenth of
  the drawing's size), the geometric relations solved for again with the
  dimensions and `Fixed` targets let go, then every dimension set to what
  it measures there; a witness that needs degenerate geometry (a line of
  no length, a circle of no radius) is not used. One that is independent
  there is `ConstraintStatus::Singular` and its entities
  `EntityStatus::Singular` (between under- and over-defined): dependent
  only where the geometry stands, as at an exact tangency. The ten exact
  tangencies of the 2D corpus are singular and no other case has a
  singular constraint; the redundant cases stay redundant. When the rank
  at the witness equals the rank here, every candidate can go there too
  and no further test is made. The witness is only built when some
  constraint could go; then `status()` costs about one more diagnosis. The removal test holds the columns
  of a constraint that decides them alone (a fixed point, a grounded body)
  and tests the others on the pieces that leave, so a hub with forty parts
  is forty small tests; the assembly gate went from 177 s to 2.7 s
  (optimised) with it.
- Driven dimensions: `Sketch::measure_constraint(&c)` and
  `SpaceSketch::measure_constraint(&c)` measure a dimension that is not in
  the sketch; `Sketch::sensitivities(&driven)`,
  `SpaceSketch::sensitivities(&driven)` and
  `rigid3d::assembly_sensitivities(system, positions, rotations, &driven)`
  give, for a single-valued driven dimension, `(index, ∂m/∂v)` for every
  active driving dimension it depends on — or `None` when the driven
  dimension is not determined by the constraints (it can change with no
  driving dimension changing). One solve per call: `∇m = Jᵀ y` over the
  rows of the components it reaches (an orthonormal basis of the rows by
  pivoted Gram–Schmidt says whether `∇m` is in their span; a thin QR of
  `J Qᵀ` gives the `y` of smallest norm, without normal equations, which
  a near-singular row squares out of reach), then `∂m/∂v_j = −y_j ∂r_j/∂v_j`.
  Where driving dimensions are redundant the derivative is split between
  them by that smallest `y`. On the 2D corpus 3 044 driven dimensions are
  determined and 213 not, exactly those `what_if().would_add()` calls
  dependent and independent, and 16 609 derivatives agree with central
  differences (move one dimension, re-solve, measure) to 1.1e-6 (the
  tangent family, solved at a near-singular tangency, is left out of the
  differences); likewise on an assembly sample (179 / 15) and on 3D and
  assembly fixtures.
- `Sketch::auto_dimensions(datum)` and `SpaceSketch::auto_dimensions(datum)`:
  dimensions that would define the sketch fully as it stands, each set to
  what it measures — the sketch is not changed. Positions are measured
  from a datum (the given point, else the first point that cannot move,
  else the first point, suggested a `Fixed` first when it can move); then
  entity by entity a radius (2D circles and arcs; 3D spheres, cylinders,
  circles, arcs), a line's length, a 3D plane's normal and its distance
  from the datum, and the x and y (3D: x, y, z) distances of its points
  from the datum. A candidate is taken when each of its equations takes
  a freedom no earlier one took: the null space of the Jacobian (over the
  gauge's effective columns, unpinned soft gauge directions taken out,
  so its dimension is the diagnosis's `dof`) is kept as an orthonormal
  basis of sparse vectors, a candidate's rows are projected onto it, and
  the directions taken are removed from the basis vectors they touch. So
  the suggestions hold where the geometry stands, add nothing redundant,
  and their equations add up to the `dof`. Every solvable case of the 2D
  corpus comes out fully defined with them (117 suggested), the
  under-constrained ones with exactly what their construction lacks. In
  3D nothing in the vocabulary dimensions a cylinder's axis or a
  spline's control points: those freedoms are left.
- `Sketch::what_if()`, `SpaceSketch::what_if()`,
  `rigid3d::assembly_what_if()` and the module `whatif`: a probe that
  tells what one more constraint would do — `would_add(&constraint)`
  gives an `Addition { verdict, removes }`, the verdict (`Independent`,
  `Redundant`, `PartiallyRedundant`, `Conflicting`) being what the
  diagnosis would say with the constraint added (independent when the
  rank grows by its number of equations; otherwise conflicting or
  partially redundant when it would name a constraint so that it does not
  now; else redundant) and `removes` the drop of `dof`. The probe keeps,
  per connected component (built on the first question about it), an
  orthonormal basis of the equilibrated independent rows, their
  least-squares step and how far each dependent row is from it, and
  projects the candidate's rows: an independent row extends the basis and
  the step, a dependent one is classified as the diagnosis classifies
  one. Where the answer could hang on how a re-pivoted factorisation
  picks its rows — the component poorly conditioned or already
  inconsistent, a row within a factor of the rank tolerance or of a
  classification threshold — and where the candidate changes more than
  rows (held columns that differ, effective columns that change, a
  component with nothing free), the components it touches are
  diagnosed exactly instead. On the 2D corpus 10 096 candidates of every
  kind (dimensions at their measured values and off them) and on a
  sample of the assembly corpus 1 443 get the diagnosis's answer, as do
  129 on 3D fixtures (plane normal length, cylinder slide included);
  about nine in ten take the incremental path. On a chain of 44
  rectangles (792 parameters) an answer takes 3.3–3.7 ms against 0.72–
  0.98 s for adding the constraint to a copy and diagnosing it (193–299×;
  42–53× on 11 rectangles); the first question about a component costs
  1.6–2× a diagnosis. `diagnose()` now runs one shared per-component step
  with the probe; its results are unchanged (every diagnosis and status
  of the 2D and assembly corpora compared byte for byte).
- `rigid3d::Constraint::equation_count()`: the scalar equations a mate
  contributes to the diagnosis (the 2D and 3D constraints have it).
- `Sketch::conflicts()`, `SpaceSketch::conflicts()`,
  `rigid3d::assembly_conflicts()` and the module `conflict`: for every
  connected component that does not solve from the current geometry —
  nor, when that solve stalls (`Stalled` or `Singular`: it could not
  move), from a start nudged off it by a hundredth of the drawing's size
  (and a hundredth of a radian for a body) —
  minimal conflicting sets (`Conflict`, constraint indices newest first;
  `suggested()` is the first). A deletion filter takes constraints out one
  at a time, newest first, and leaves out each one the rest still fails
  without; the newest member of what is left is taken out and the filter
  runs again until the component solves, so taking out every suggestion
  lets the system solve. A conflicting dependency group of the diagnosis
  that fails on its own is filtered instead of the whole component. Each
  test solves a copy (the host's geometry is not touched); a solve that
  only succeeds by collapsing geometry (a line of no length, a circle of
  no radius, a plane normal or cylinder axis of no length) counts as
  failing. The nudge tells a set that cannot hold from one that only
  stalls where it stands, at a configuration where a relation has no
  first-order slope: two axes a concentric mate must align exactly
  perpendicular, a line that must tilt lying exactly flat, two points
  given a distance on top of each other. Such a set is not a conflict
  (the solve of the sketch itself still stalls there; the host separates
  the geometry first), and a conflict next to it names only the
  constraints that disagree: the assembly corpus's two concentric mates
  that ask for different axes are `{1, 0}`, where a search from where the
  bodies stood named the second one alone. Every conflicting case of the
  2D (20), assembly (23) and 3D (8) corpora reports the set its
  construction says, and the others none;
  seeded faults in `tests/conflicts.rs` cover a conflict the linear
  diagnosis cannot see (two distances too short to bridge two fixed
  points), a constraint of the component outside the conflict, two
  conflicts in one component, suppressed constraints and a start with no
  slope.
- `Sketch::freedoms()`, `SpaceSketch::freedoms()`,
  `rigid3d::assembly_freedoms()` and the module `freedom`: how each entity
  can still move, in geometric terms (`EntityFreedom`, `None` for a removed
  entity). `motions` are the motions of the entity while the rest of the
  system may move along (the null space of the constraint Jacobian
  restricted to it; empty exactly when `status()` does not call it
  under-defined); `own` are those left with everything else held — for an
  assembly body, the joint its mates leave it relative to its neighbours.
  Each is a list of `Motion2` / `Motion3`: `Translate { direction }`,
  `Rotate { center }` (2D) or `Rotate { axis, point }` and
  `Screw { axis, point, pitch }` (3D), `Resize { what }` for one `Measure`
  of the shape (`Length`, `Radius`, `Sweep`), and `Other { velocity }`
  (raw, per stored parameter) for what is none of these. A space of
  several motions is given in a fixed basis: translations first (the world
  axes where they are all free), then turns (about one point when they
  share one), then one measure each, then the rest. Representation
  freedoms (a plane's normal length, a cylinder's axis slide and rescale)
  are not motions. Every entity of the 2D corpus (13 075) and every body of
  the assembly corpus (4 749; the 40 of conflicting cases only checked
  against their status) reports the motions its case's construction says
  (`entity_freedoms_match_the_labels`, `body_freedoms_match_the_labels`):
  for example the shaft turning about its hole's axis, and two free bodies
  joined by a coincidence, a concentric mate, or a coincidence and a
  parallel keeping a ball joint, a cylindrical joint, or a hinge relative
  to each other. First order, like the diagnosis: at a singular
  configuration (an exact tangency) the motions are those of the
  linearisation.
- Feature `rayon` (off by default): the connected components of a solve
  run on several threads. Consecutive components are grouped into one
  task per 96 equations, at most one per thread, each holding about the
  same number of equations; a system of fewer than 192 equations is
  solved in turn as before. Each task solves on its own copy of the
  parameters and the moved ones are copied back, so the results are
  bitwise those of the sequential solve (all 21 437 solves of the test
  suite compared, once with the parallel path forced on every
  multi-component system and once as shipped; two unit tests compare the
  parameter vectors of the two paths). Medians of a three-round A/B on
  24 threads: 20 independent rectangles solve 41% faster, 200 of them 64%
  faster (2.8×), 40 bodies grounded one by one 14% faster. A system below
  the threshold takes the sequential path but still pays for the feature:
  the 5- and 20-body stars are 14% and 7% slower with it, the 5-body
  chain 5%; one-component solves are within −1% to +6% (round scatter).
  Without the feature the code that runs is the sequential solve as
  before; the default build measured within ±4% of the previous commit,
  except two 5-body assembly benchmarks: the chain at +9.8% in one run
  and level in a second, and the diagnosis of the star at +8% in both,
  cause not found (it is not the layout of the evaluation cache,
  measured both ways). With the feature,
  the rigid family's per-constraint evaluation cache takes a lock (one
  per constraint, never contended); without it the cache is a `RefCell`
  per constraint as before.

- `SolveStatus` (`Converged`, `MaxIterations`, `Stalled`, `Singular`,
  `Diverged`), reported in `SolveResult::status`.
- `SolveOptions` (tolerance, iteration limit, failure policy) and
  `FailurePolicy` for the 2D and 3D-geometric families, with
  `Sketch::solve_with`, `Sketch::solve_selected_with`,
  `SpaceSketch::solve_with`, `SpaceSketch::solve_selected_with`,
  `SpaceSketch::solve_incremental_with`, `solver::solve_with`,
  `solver::solve_components_with`, `space3d::solver::solve_space_with`,
  `space3d::solver::solve_components_with` and `numerics::newton_solve_with`.
- **Editing a 2D sketch in place.** Entity ids and constraint indices are
  stable (a removed slot is left behind, nothing shifts):
  - `Sketch::remove_constraint`, `Sketch::set_constraint_enabled` (a
    suppressed dimension is a reference dimension), `Sketch::replace_constraint`,
    `Sketch::constraint_state` and the `ConstraintState` enum;
  - `Sketch::remove_entity`, which removes the constraints on the entity
    with it, and `Sketch::is_entity_removed`;
  - `Sketch::set_constraint_value` / `constraint_value` to drive a dimension
    without rebuilding, and `Sketch::measure` to read one;
  - `Sketch::topology_revision`, which changes only on structural edits;
  - `Sketch::validate` and `SketchError` for dangling references, wrong
    entity kinds and non-finite values;
  - on `Constraint`: `references`, `value`, `set_value`, `measure`,
    `has_finite_values`; on `PointRef`: `entity`, `expected_kinds`.
- **Editing a 3D sketch in place**, with the same methods on `SpaceSketch`:
  `remove_constraint`, `set_constraint_enabled`, `replace_constraint`,
  `constraint_state`, `remove_entity`, `is_entity_removed`,
  `set_constraint_value` / `constraint_value`, `measure`,
  `topology_revision` and `validate`. A removed plane or cylinder takes its
  representation freedoms out of the DOF count with it.
  - `SketchError` is generic over the entity-kind type, so both families
    report through one enum; `space3d::SpaceSketchError` is the 3D
    instance. `validate` also reports a spline control point that does not
    exist (`ControlPointOutOfRange`).
  - on `SpaceConstraint`: `references`, `control_point_indices`, `value`,
    `set_value`, `measure`, `has_finite_values`; on `SpacePointRef`:
    `entity`, `expected_kinds`, `point_coords`.
  - Angles are measured as principal values (`[0, π]` between two lines or
    two planes, `[0, π/2]` between a line and a plane), because that is all
    the angle equations themselves distinguish.
- **Editing an assembly in place**, on `rigid3d::ConstraintSystem`, with
  the methods of the two sketches: `remove_constraint`,
  `set_constraint_enabled`, `replace_constraint`, `constraint_state`,
  `set_constraint_value` / `constraint_value`, `measure` (given the poses),
  `topology_revision` and `validate`, plus `add_component`,
  `remove_component`, `is_component_removed`, `live_components`,
  `is_active` and `active_constraints`. A suppressed or removed constraint
  has no equation; a removed component is not solved for and counts no
  freedom, while its slot in the pose arrays stays.
  - `validate` reports `rigid3d::AssemblyError`: a component that does not
    exist or was removed, a non-finite number, a direction or rotation of
    zero length, one component on both sides of a constraint.
  - on `ConstraintKind`: `value`, `set_value`, `measure`,
    `has_finite_values`, `has_usable_directions`.
- `rigid3d::assembly_mobility`: which of each body's six coordinates can
  still move at a pose.
- `serde` support for the rigid-pose model: `rigid3d::Constraint`,
  `ConstraintKind`, `ConstraintType` and `ConstraintSystem`. They are also
  `PartialEq` now, and `Constraint` is `Copy`.
- `rigid3d::Constraint::new`, and on `ConstraintKind`: `constraint_type`,
  `bodies`, `map_bodies`, `dof_removed`.
- `Sketch::structural_dof_estimate` and `SpaceSketch::structural_dof_estimate`.
- `rigid3d::AssemblyDiagnosis::rank` and `dependency_groups` (by mate id):
  the assembly diagnosis now reports what the 2D and 3D ones do.
- A criterion benchmark harness (`cargo bench`, `benches/solve.rs`) and the
  recorded numbers in `benches/BASELINE.md`.
- `.gitattributes` pinning LF line endings.
- Tests for the failure policy (`tests/failure_policy.rs`) and for the DOF
  account (`tests/dof_account.rs`).

### Fixed

- **Repeated solves of an assembly in a plane no longer slow down a hundredfold.**
  What is out of its plane comes to nothing by squaring at every iteration, and after
  a few solves it was a number too small for a processor to be fast with (a drag
  frame of a six-bar took 30 to 80 ms instead of 1). A pose that a step moves keeps no
  coordinate below `1e-100`. Of 304 000 solves of the test suite, 367 came out
  different, by `2e-41` or less.

- **An arc's end taken to the top of its circle comes back the way it went.**
  With only its height (or its x) given, the end hardly moves along that at
  the top, and the Newton step back down was tens of thousands of radians: it
  landed anywhere on the circle, with an end angle that had lost half its
  digits. One step now turns the end of an arc by at most a radian, as it
  does a contact. Of 300 arcs driven to or near the top and back, 48 used to
  come back to another place and 60 solves left an angle beyond 50 radians;
  none does now. Of the 44 009 solves of the test suite, 12 take one
  iteration more and end in the same place; the others are the same to the
  last bit.
- **A mate between two features of one body takes none of its freedoms.**
  The Jacobian of `Coincident`, `Distance`, `Angle`, `Perpendicular`,
  `PointOnPlane` and `Lock` kept only the second body's share when both
  ends are on the same body, so such a mate counted as holding it (a
  distance between two of its points: five freedoms left instead of six) and
  a solve tried to move the body to meet it.
- **The diagnosis finds a redundancy that runs through many constraints.**
  It asked for the combination of independent rows that makes up a
  dependent one from normal equations with a Tikhonov term of `1e-10`,
  which leaves the answer short by about that over the square of the
  smallest singular value; a group whose combination missed the row by more
  than `1e-9` was dropped, and a consistent row that missed by as much was
  called partially redundant. From two joined rectangles, or a row of
  twenty midpoints, on, `dependency_groups` was therefore empty or
  incomplete, and `status()`, which goes by the groups, left the redundant
  constraints unmarked: of eight joined rectangles with a pair of sides
  also held equal in each it marked none of 24. The combinations now come
  from the factor the rank was read off, with no such term. Compared on
  every distinct system the test suite diagnoses (7 999): degrees of
  freedom, rank and conflicts are the same in all; 97 no longer call a
  consistent row `partially_redundant` but `redundant`, and 1 257 have a
  dependency group more (in 16 of them in place of one that had rows in it
  that take no part). All three
  families (`tests/status.rs`).
- **`Sketch::point_coords` reads an arc's ends where they are.** For
  `PointRef::ArcStart` and `PointRef::ArcEnd`, which are derived from the
  arc's centre, radius and angles, it gave the centre. (`PointRef`'s own
  `point_coords` was right, and so were the constraints, which use that
  one.) A host that worked the ends out itself can stop.
- **A line tangent to a circle where it starts or ends on the circle is
  solved exactly, and diagnosed as what it is.** That is how a sketcher
  draws a line leaving an arc: the line starts where the arc ends (or on
  the circle), and the two are tangent there. The tangency's own equation,
  the distance from the centre to the line less the radius, changes only
  at second order as the line turns about a point on the circle, so at
  the solution it was a double root: Newton converged linearly (12–21
  iterations), the contact point landed up to 6e-6 off the exact one at
  the default tolerance, and `status()` called the sketch well defined
  only because of that error (singular where it was drawn exactly). When
  another active constraint puts an end of the line on the circle —
  `PointOnCircle`, or a coincidence with an end of the arc — the tangency
  is now solved and diagnosed at that point, as the line running along the
  circle's tangent there with the same sign: one simple root, the same
  solution. Those sketches converge in 2–4 iterations to the exact contact
  point (an error of 0 to 8e-25 where it was 6e-6) and read as determined
  (`tests/tangency.rs`). An under-defined one may come to rest elsewhere
  on its solution set: the corpus's three `under-tangent-` cases take 15
  iterations instead of 50 and end up to 5.3e-2 from where they did; no
  status in the test suite changes. `would_add` answers a candidate that
  turns a tangency regular this way by diagnosing with and without it,
  as the diagnosis does. Not covered: a contact point pinned some other
  way (by distances, as the corpus's tangent family does), and two circles
  or arcs tangent at a shared point — still double roots.

- **A tolerance tighter than the default no longer makes a solve at a
  tangency fail.** A line tangent to a circle at a point the other
  constraints put on the circle — its start pinned there, as the 2D
  corpus's tangent family has it — sits on a double root: the position
  is only determined to about the square root of the tolerance (2e-5 at
  the default), and the way to have it closer is a tighter tolerance. That
  way was shut: at 1e-12 and 1e-14 every such solve ran out of its hundred
  iterations, because the Newton step of the 2D and 3D-geometric families
  carried a Tikhonov term of 1e-10, which shortened the step along the
  direction the double root leaves weakly determined as soon as its
  squared singular value came down to that size — while the pivots of the
  normal equations still looked well conditioned, so the step was not
  taken by QR either. The step now carries no such term (a singular or
  ill-conditioned system already takes its step from a rank-truncated QR):
  those solves converge in 16–24 iterations, to 1.2e-6 and 2.9e-7. Over
  the test suite 2% fewer Newton iterations, 4 154 of 42 765 solves end
  elsewhere — by at most 4.9e-5, at the corpus's exact tangencies; 2 223
  of them by less than 1e-9 — and one status changes, for the better: a
  needle triangle at a tolerance of 1e-16 is met exactly rather than to
  the precision of its numbers. The corpora's metrics are unchanged but
  the worst small-drift round trip, which goes from 6.79e-5 to 2.70e-5.

- **An angle changed by more than a quarter turn keeps its line running
  the way it ran, and one changed across a half turn gets there.** The
  equation of a 2D angle, `sin(angle − θ) = 0`, holds for the line and
  for the line reversed, and the branch guard told the two apart by which
  way the angle opened (`sin θ`) — which a reversed line can share with
  the one asked for, and which an angle taken across a half turn changes
  legitimately. Over every change between ten angles round the circle,
  from a line along its angle and from one against it (180 changes), 74
  came out with the line reversed and `Converged` (from 100° to 220°, the
  line at 40°), 6 stalled (from 100° to 190°, at 178.75°) and 12 reported
  a `BranchFlip` that was none; a round trip that swept an angle past a
  half turn and stepped it back by more than a quarter could end
  reversed. The witness is now whether the line runs along the angle or
  against it, `cos(angle − θ)`, taken before a solve against the value
  the geometry was solved for and after it against the new one (and by a
  walked jump at each stop): all 180 changes keep the line's side, arrive
  and report nothing, and a localized solve, which does not walk, says
  `BranchFlip` when it lands on the reversed line. Of the tests there
  were, only the new corpus round trip solves anything differently (it
  changes angles). The 3D and assembly angles are cosines of an unsigned
  angle, which a reversed direction does not satisfy, and have no such
  pair.

- **A drawing that only slides keeps up with the cursor.** One frame of a drag
  let the whole configuration move four times what the handles were asked to,
  and a drawing that slides moves as far at every point of it: of rectangles
  joined in a row, all their sizes given and nothing held, ten stayed 1% of
  the way behind and forty 13%, at eight substeps and 7.3 ms a frame. A step in
  which nothing goes further than the handles do is now taken whole: both
  arrive, the forty in 1.0 ms. Linkages pulled out of reach go as they did.
  A body taken by a point off its middle turns as well as slides, and is not cut
  short either.

- **The debug-build check of the Jacobians allows for the rounding of a large
  value.** It allowed for that of the parameters an equation is computed from,
  and not for that of the number it comes to: a dimension of ten million on
  geometry near the origin could be called a wrong derivative.

- **A circle is not dragged inside out, and a solve that turns one inside
  out says so.** Where a radius is added to a distance or taken from one —
  a tangency or a gap to a line, to a point or to another circle — the
  equation holds on through a radius of nothing, and the circle comes out
  on the other side of what it touches with a negative one. The branch guard
  watched only the side of a `Tangent`, and that only while the radius was
  positive: a circle dragged across its tangent line crossed it in 504 of
  504 drags with nothing said, and so it was with every one of those
  relations. Their witnesses now have the sign of each radius: the drag
  stops where the circle is a point and reports `SolveStatus::BranchFlip`,
  and a solve (2D, and the 3D tangencies of spheres, cylinders and circles)
  keeps its solution and reports the same. A drag ends elsewhere than it did
  only where a circle went through a radius of nothing; a solve finds what
  it found. A sketch stored with a negative radius is held to that in the
  same way: driving the radius with a dimension brings it back. Of 3D circles
  tangent on the inside, which is inside the other is now watched, as of
  spheres and cylinders.

- **`conflicts()` no longer panics on a sketch with collapsed geometry**
  (`Sketch::conflicts`, `SpaceSketch::conflicts`). A test solve that
  left any entity collapsed — a line of no length, a circle of no radius
  — counted as failing, including an entity that was collapsed before
  the solve, as the host drew it (a line from a click without a drag),
  even one no constraint touches. Then every test failed, the empty set
  as well, and the deletion filter panicked on the empty set it was left
  with. Now only what the test solve collapsed counts, the rule the 3D
  solve already keeps: next to a line drawn with no length a sketch that
  solves has no conflict, and two pins that disagree are reported as
  before. In 3D the search now leaves the test to the solve, which
  already fails a solve that collapses geometry; the search's own check
  was the one that also caught geometry drawn collapsed.
- **A debug build no longer panics on a solve that starts on a corner of
  its residuals.** The internal tangency of two spheres is `|r1 − r2|`
  against the distance between their centres, which has no derivative
  where the radii are equal: an implementation differentiates one side of
  the corner, which it is entitled to do, while a central difference
  across the corner resolves to neither side. The debug-build cross-check
  of the analytic Jacobian took the two differences agreeing with each
  other as proof that the analytic entry was wrong and asserted. It now
  recognises a corner — the two one-sided differences disagree, which for
  a smooth residual they do not — and leaves such a row unjudged. Release
  builds never ran the check and are unaffected.
- **A 3D solve no longer accepts collapsed geometry.** Every relation
  between two directions is stated as a cross product, which the zero
  vector satisfies whatever it is crossed with, so two plane-normal
  constraints that disagree were "solved" in one iteration at a residual
  of zero — on a plane with no normal at all. A component whose solve
  leaves an entity collapsed (a line of no length, a plane normal or
  cylinder axis of no length, a sphere, cylinder, circle or arc of no
  radius) is now a failed solve: the component is put back where it
  started, as a failed solve is, and the status is `Stalled`. Geometry
  that was already collapsed before the solve is left alone — this solve
  did not break it. `SpaceSketch::conflicts` already did not count such a
  solve as a solution and is unchanged; it now leaves the test to the
  solver (see the entry on collapsed geometry above).
- **`mobility()` could report a held parameter as movable** (2D, 3D and
  assemblies). Its elimination chose each pivot column over all the rows
  left but then eliminated with whatever row stood at the pivot position,
  which need not contain that column; the rows below were then corrupted
  and a parameter that nothing lets move could come out movable. Seen on
  the 2D corpus in all ten open distance chains (`under-chain-*`), whose
  anchor — fixed by a `Fixed` constraint — had its y reported movable; the
  other 310 cases are unchanged. The row with the largest entry in the
  pivot column is now brought to the pivot position first. The same fix is
  in the dense routine of the same algorithm, which only its tests use.
- **`LineLength` on a line of zero length divided zero by zero.** Its
  derivative was `dx / |d|` with no guard, so the solve ended at once as
  `Diverged`, the status for numbers that are not numbers. A line of zero
  length has no direction; its length now has no gradient there, as a
  distance between coincident points already had none, and the solve ends
  as `Stalled` with the geometry put back. `tests/degenerate.rs` surveys
  sixteen degenerate starts (zero-length lines, zero radii, coincident
  points, NaN and infinite coordinates and dimensions) in all three
  families: none panics or leaves a NaN behind, and a failed solve leaves
  the geometry as it was; this was the one wrong status.
- **Two spline constraints of the 3D family had wrong derivatives**, and no
  test covered any of the four.
  - `PointOnSpline` held the nearest point on the curve fixed while
    differentiating, which is right only when the point is already on the
    curve. Debug builds compare the analytic Jacobian with finite
    differences at the start of every solve and panic on a mismatch, so a
    point that started off the curve panicked there; release builds
    iterated with the inexact rows. The rows now follow the nearest point,
    and handle a point that lies beyond an end of the curve.
  - `SplineControlPointSymmetric` had no derivative with respect to its
    mirror line, and incomplete ones for the control points. A free mirror
    line never moved and was not connected to the spline in the
    decomposition. The constraint now shares the rows of `Symmetric`, which
    has the same equations.
  - `PointOnSpline` on a spline without control points underflowed an
    index while building its rows (a panic in debug builds).

  All four spline constraints are now in the per-variant
  Jacobian-versus-finite-difference test and have solve tests.
- **`diagnose_assembly` reported every `Parallel` and `Concentric` mate as
  redundant**, including one that was alone in the assembly, and listed it
  in a dependency group. A lone `Concentric` also put the `Fixed` of the
  body it was mated to on the redundant list. The spare rows of those mates
  were the cause; with as many rows as freedoms the reports are gone, and a
  genuinely repeated mate is still found (`tests/assembly_rank.rs`).
- **Debug builds panicked on large coordinates and on small geometry.**
  The Jacobian cross-check that debug builds run at the start of a solve
  differenced with a fixed step of 1e-7. That is a single float spacing at
  a coordinate of 1e9 and a tenth of a feature 1e-6 across, and in both
  cases the difference disagreed with a correct Jacobian and the check
  panicked. The check now allows for the rounding of the residuals, puts a
  mismatch to a second difference at half the step, and only panics when
  the two differences agree with each other against the analytic value.
  The finite-difference Jacobian of `numerics::newton_solve` widens its
  step where 1e-7 is too few float spacings to difference across.
- **The orientation error of `Fixed` and `Lock` depended on the sign of a
  quaternion.** A quaternion and its negative are the same rotation, but
  the rotation vector was read off as it came: a part 0.001 rad from where
  a lock wanted it reported an error of 0.001 in one sign and 6.282 (a full
  turn less 0.001) in the other. The solves tried still ended at the right
  pose, but the `error` reported for such a pose was wrong, and
  `diagnose_assembly` called two constraints that asked for the same
  orientation in opposite signs conflicting. The rotation is now always
  taken the short way round.
- An orientation error below about 2e-8 rad read as exactly zero, because
  the conversion from a quaternion to a rotation vector gave up there. It
  is now accurate at any size.
- glam's `serde` support was compiled in whether or not this crate's `serde`
  feature was on. It now follows the feature, so a default build pulls in no
  serde at all.
- The corpus manifest tests failed on checkouts with CRLF line endings
  (Git for Windows' default); they now compare modulo line endings, and the
  repository pins LF.
- `cargo fmt --check` and `cargo clippy --all-targets --all-features
  -- -D warnings`, the first two CI steps, did not pass on the 0.1.0 tree.
- Gaussian elimination panicked on a NaN matrix entry; non-finite values now
  end the solve as `Diverged`.
- The corpus tests never wrote their JSON reports (`CARGO_TARGET_TMPDIR` is
  only set at compile time).
- `cargo doc` built with 59 unresolved-link warnings (bracketed parameter
  offsets in the entity tables read as links); it is clean now.
- The unit test `large_system_makes_progress` built its grid with
  overlapping parameters, which is why it never converged. With the layout
  fixed it converges and is now `grid_system_converges`.

### Internal

- **Property tests** (`tests/properties.rs`, `proptest`): on 2D sketches, 3D
  sketches and assemblies drawn at random, a solve that converges meets every
  constraint and stays where it is when solved again, the same solve twice is the
  same to the last bit, a constraint `status()` calls redundant can go without the
  solution moving, and degenerate geometry (points on each other, lines of no
  length, coordinates of a million next to ones of a billionth) is reported, never
  a panic. The cases are the same on every run; `GCS_PROPTEST_SEED=<n>` explores
  twenty times as many others. They found that the debug-build check of the
  analytic Jacobian against differences raised false alarms where the residual is
  not differentiable (the tip of a cone, a line next to no length): it now judges
  only where the differences agree at a step a sixty-fourth as long and at a point
  next to the one checked.
- A review of the whole crate took 3 200 of 28 400 lines out of `src/`
  without changing a result: the solves, diagnoses and public queries of the
  test suite are the same to the last bit. The 2D and 3D equations are
  written on vectors; a component is factored once (`system::Component`) for
  the diagnosis, `status` and `what_if`; a mate is evaluated on its own; the
  three families share the code around the pipeline as well. It is described
  in `docs/CATCHUP_PLAN.md`, §14.5.
- The 2D and 3D-geometric families run through one implementation of the
  decomposition, the per-component solve and the diagnosis
  (`src/system.rs`); each family is now an adapter that supplies residuals
  and Jacobian rows, plus the plane and cylinder gauge for 3D. Results are
  unchanged: the corpus reports are identical to the last digit.
- The rigid-pose family is on that pipeline too: its diagnosis is the
  shared diagnosis run over six columns per body, and its solve is the
  shared per-component solve. The Newton core steps through a `StepSpace`,
  so a pose (translation plus unit quaternion) is stepped by the same loop
  as plain parameters. The family's own Gauss–Newton loop and its copy of
  the QR analysis are gone.
- The drag predictor is built in `src/drag.rs` from `system::handle_map`
  (the rows of `R P` for the pulls, over the free columns), which replaces
  `system::tangent_step` and its least-squares step.
- The persistence tests (`tests/persistence.rs`) drive a dimension away
  and back on one sketch, each solve starting where the last one left the
  geometry, instead of rebuilding the sketch at every value — which made
  the old round trip the same computation twice over, unable to drift (a
  solver with a ten-thousand-times looser tolerance and no convergence
  polish passes the old tests and fails the new ones). The value goes up
  to ten times and down to a tenth, in one jump and step by step. The SSS
  triangle turned out to be free to turn about its fixed corner and now
  holds its base horizontal; its free version tests what an under-defined
  sketch keeps (its branch, and a drift within how far the value went).
  `tests/corpus.rs` round-trips every dimension of every determined,
  singular and under-defined case the same way: 5 999 round trips, worst
  drift 8.9e-16 for a determined case off exact tangency, 6.8e-5 at one,
  7.4e-3 for an under-defined case (whose sweep comes back by a step of
  half the value).

### Performance

- **The steps of a large system are taken with its sparse Jacobian.** From 64
  unknowns in a component on, the Gauss–Newton step comes from conjugate gradients
  with a sparse Cholesky factor for their preconditioner, and no longer from a dense
  factorisation, whose cost is cubic. It is the same step, the shortest one, of
  mechanisms and of redundant loops as well, and the polishing at the end takes it
  from the same factor. A chain of 500 bodies: 82 s → 19 ms; already solved, 14 s →
  13 ms. 500 bodies of redundant loops take 40 ms, 1000 of either 39 to 120 ms.
  The 3D truss of 780 parameters 365 → 8.8 ms, an assembly of 40 bodies 4.1 → 1.7
  ms, a linkage of 20 bodies with four loops 71 → 8 ms; what is smaller is as it was.
  Of 304 000 solves and queries of the test suite
  73 solves came out different, all but two by 1e-10 or less and those by 2e-7
  along what nothing holds, none with another status.
- **The diagnosis is sparse.** What depends on what and what is free to move comes
  from an elimination in an order that keeps the rows sparse, and no longer from dense
  factorisations, whose cost is cubic: `diagnose()`, `status()`, `freedoms()`, `mobility()`, `auto_dimensions()`,
  `would_add()` and `sensitivities()`, of all three families. `diagnose_assembly` of a
  driven chain of 200 bodies 3.1 s → 4 ms, of 500 bodies 8 to 33 ms, of 1000 17 to 100
  ms; a 2D sketch of 1024 parameters in one piece: `status()` 166 → 3 ms, `mobility()`
  795 → 1.4 ms, `sensitivities()` 7.6 s → 1.3 ms, the first `would_add()` 622 → 2 ms.
  An assembly of 20 bodies 5 → 0.7 ms; what is very small costs what it did. The
  rank and the degrees of freedom of all 31 000 diagnoses of the test suite are the
  same, and so are all its 2117 statuses; what is named is not (see above).
- **Rows with a column to themselves are taken out of the dense
  factorisations.** An equation that has a parameter no other has is met by
  that parameter whatever the others do. The shortest step of an
  under-constrained system, the diagnosis, and the motions behind `status()`
  and `freedoms()` are now worked out on what is left when those are out, and
  of geometry that is drawn one after the other, or of a rigid group, that is
  next to nothing. Nor are the normal equations of a system with fewer
  equations than unknowns factored any more, to find them singular. A rigid
  group of 200 lines: a dimension changed 1005 → 1 ms, a frame of a drag 4355 →
  2 ms, `diagnose()` 400 → 7 ms, `status()` 1583 → 12 ms. Sketches there were:
  `diagnose()` of a chain of 198 entities 8.1 → 0.33 ms and of 792 783 → 6.6 ms, a
  frame of a drag over braced rectangles (642 parameters) 5.2 → 1.4 ms, the
  rest as it was. Of 257 000 solves and queries of the test suite some ten came
  out different, by 1e-10, and two diagnoses name another constraint of the
  same redundant group.

- **2D solves, the diagnosis and `status()` are faster.** Against the state
  before the review of 2026-12-03: warm 2D re-solves 15–25%, cold ones 7–12%,
  assembly solves 4–17%, diagnoses 4–26%, and `status()` of a sketch with
  redundancies about 40% (25 joined rectangles 226 → 131 ms; a hundred lines
  on one point 193 → 214 ms, the one case that is slower). The numbers are in
  `benches/BASELINE.md`.
- **`status()` no longer factors a component once per constraint in
  question.** Whether a constraint of a dependency could go is read off the
  relations between the rows of its component, one factorisation for all of
  them, where each was taken out and the rest factored anew (that is still
  what settles a case too close to call; none of the 26 859 in the test suite
  is). Joined rectangles with a redundancy each, 2 / 8 / 25 of them: 1.4 /
  40 / 4 670 ms → 0.23 / 7.3 / 195 ms, with the redundancies found. The
  diagnosis itself takes 16–41% less where there are dependent rows
  (`assembly/diagnose_star`, `space/diagnose_truss`) and the same where
  there are none.
- **A minimum-norm step no longer works through rows with no entries.** A
  2D component solved over alias classes lays out the rows its classes
  absorb with no entries, and the QR that takes an under-determined or
  ill-conditioned Newton step ran over every one of them. On forty
  rectangles in one component with each diagonal held (602 rows, 40 with
  entries, 80 columns) that was 1.08 ms of every step; it is 0.10 ms
  without them, and a solve of the component 1.21 → 0.23 ms. A drag frame
  of it: 8.1 → 2.6 ms (the `report_drag_frames` way of timing), criterion
  `sketch/drag_frame/braced/642` 16.8 → 5.2 ms; the other 2D benchmarks
  and the drags of `tests/drag.rs` within the noise (`solve_chain/54` +7%
  in each of three rounds, a fixture that never reaches the step: build
  layout). A row of zeros moves no solution, so the step is the same but
  for rounding: of the 39 325 Newton solves of the test suite, 868 end
  elsewhere in the last bits or more — at most 6.8e-7 in a parameter, 14
  with another iteration count, none with another status — and the
  corpora are as they were.
- **A drag frame of a large component takes a fraction of a millisecond
  where it took tens.** The drag's predictor (the handle map) factored the
  regularised normal equations of the whole component densely, once per
  substep: on forty free rectangles in one component (642 columns), 18 ms
  of a 20 ms frame. It now factors them by a sparse Cholesky with a
  minimum-degree order, keeps the analysis of their pattern (the order,
  where the factor has entries) for the length of the drag, and
  `begin_drag` takes the first handle map, which the first frame used to
  take a second time. That drag: 20.9 → 0.26 ms a frame, 42.6 → 0.50 ms
  at the 99th percentile (medians of three rounds of `report_drag_frames`);
  with each rectangle's diagonal held, so that the corrector iterates,
  341 → 23 ms (criterion, `sketch/drag_frame/braced/642`, whose readings
  on this machine run about twice the report's); `begin_drag`, which now
  takes the first map, 0.11 → 0.92 ms (criterion). The small drags of
  `tests/drag.rs` stay within the noise but for the tangent circle chain,
  0.038 → 0.042 ms in each of three rounds. The predictor's arithmetic is
  not the old one, so a frame moves at the level of the projector's
  conditioning — the rectangle corner's worst tracking error 2.83e-10 →
  6.91e-10, where five loops of 33 frames end on 200-entity drags (free,
  dimensioned, braced, a grid of distances) by up to 1.7e-9 — and the
  corpora are as they were. A frame whose corrector has to iterate over a large component is
  as slow as that solve (see `ROADMAP.md`).
- **Re-solving a 2D sketch made of small blocks is faster again; the
  first solve after a change of structure is slower.** With the blocks
  laid out once in the kept plan and solved by a few dense Newton steps
  each, re-solving a chain of 3, 11 and 44 rectangles takes 44%, 46% and
  67% less (0.021 → 0.012 ms, 0.073 → 0.040 ms, 0.472 → 0.158 ms). A
  first solve pays for the decomposition and the layout of every block:
  +25% for chains of 3 and 11 rectangles, +18% and +22% for fields of 20
  and 200, −9% for the chain of 44. The 3D and assembly benchmarks are not
  split and stay within −2.6% to +4.3% (the smallest assembly fixtures
  +7.5% and +8.8%, a size they have moved by before on changes that did
  not touch them; not looked into).
- **A 2D sketch re-solved after a dimension edit or a drag takes about
  half the time.** Of a re-solve after the elimination of trivial
  equations, most was work that depends on the structure alone: splitting
  the system into components, listing the columns of every equation,
  laying out the Jacobian and the step space of the alias classes (32–72%
  on four rectangle fixtures, measured with temporary timers). A `Sketch`
  now keeps all of that between solves (`system::Plans`, behind an `Arc`
  so that a clone shares it) while its topology revision and its entity
  list are unchanged, and recomputes only what follows the values: the
  offsets of the classes, the size of each component, the Newton loop.
  The results are bitwise those of a solve that keeps nothing (every one
  of the 20 865 solves of the test suite compared). Re-solving a chain of
  3, 11 and 44 rectangles takes 49%, 50% and 40% less (0.040 → 0.021 ms,
  0.148 → 0.073 ms, 0.768 → 0.461 ms); a first solve costs the same as
  before (−4% to +2.4%). The layout's column map now spans only the
  columns a component touches rather than every column up to its highest,
  which a kept layout of one of 200 small components had made a few
  hundred times too large. The 3D and rigid-pose families do not keep
  anything yet.
- **2D solves of sketches built from coincidences, fixed points and
  horizontal / vertical lines are many times faster**, because those
  equations are eliminated before the solve (see "Changed"). The
  benchmark fixtures are rectangles, of whose 18 parameters 2 are left to
  iterate on: a chain of 44 rectangles (792 parameters) solves in 0.77 ms
  instead of 198 ms, of 11 (198) in 0.14 ms instead of 3.1 ms, of 3 (54)
  in 0.041 ms instead of 0.137 ms; fields of 20 and 200 independent
  rectangles take 42% and 34% less. A sketch of distances and angles has
  nothing to eliminate and gains nothing. The 3D and rigid-pose families
  are unchanged in what they compute; their benchmarks moved by −0.7% to
  +9.5% (the assembly chain +4–10%, the 3D truss +1.5–3%), for a cause not
  identified (`benches/BASELINE.md`).
- **The Jacobian of a solve is stored sparse.** It was a dense
  equations × free-parameters matrix: every iteration zeroed it, the
  analytic rows were written into it through a hash map from parameter to
  column, and the non-zero entries were then gathered out of it again —
  once for the linear model, again after weighting, again for the normal
  equations. A constraint touches a handful of parameters, so all of that
  was work on zeros, growing with the product of the two sizes. Now each
  connected component lays out its pattern once (compressed sparse rows:
  per equation, the free columns its constraint lists) together with the
  slot of every entry its constraint emits, and each Jacobian writes its
  derivatives straight into those slots; weighting, the linear model, the
  normal equations, the QR step and the polish all read the same rows.
  The residual closure also writes into the loop's buffer instead of a new
  vector. The arithmetic is unchanged and so are the results, bitwise:
  every one of the 21 437 solves of the test suite (2D, 3D and assembly
  corpora included) ends with the same status, iteration count, residual
  and parameters, compared bit for bit. Solves of one component take
  13–29% less time at 18–60 parameters (`space/solve_truss/60` −29%,
  `sketch/solve_chain/54` −18%, `sketch/solve_field/360` −19%), 5–12% at
  198–240, and 3–6% at 780–792, where the dense factorisation of the normal
  matrix is most of the work; the assembly fixtures gain 3–6%. Allocations
  per solve fall by a third to two thirds (temporary counter: 954 → 644
  on the 54-parameter chain, 8 707 → 3 068 on the 240-parameter truss).
- **A solve allocates about half as often.** Of what the sparse Jacobian
  left, two things allocated in proportion to the size: the normal matrix,
  a vector per row (n + 1 allocations for every step), and the layout of
  the pattern, which gave every row its own vector, and whose scratch rows
  were dropped and grown again (several reallocations each) for every
  constraint. The normal matrix and its LU factors are now one row-major
  buffer, with the same pivots, updates and order; the layout writes its
  columns straight into the pattern and shares one set of scratch rows
  with every Jacobian build of the solve. Results are bitwise unchanged
  (the same 21 437-solve comparison). The flat factorisation is also
  quicker in itself — 57% at 18 unknowns, 32% at 54, 25% at 200, 3% at
  790 — and the diagnosis, whose Gram system uses it, gains with it.
  Medians of a three-round A/B: solves of 18–60 parameters take 24–34%
  less time, the assembly fixtures 23–31% less (all but the 40-body
  chain), 198–240 parameters 7–12% less; the largest fixtures (40-body
  chain, 780–792 parameters) are within the scatter of the machine
  (+5% to −6%, every round overlapping). Allocations per solve: 644 → 359 on the 54-parameter
  chain, 3 068 → 733 on the 240-parameter truss, 613 → 311 on the 5-body
  assembly chain.
- **The convergence polish factors once.** After the tolerance is met,
  up to four unregularised Gauss–Newton steps nail the result to rounding;
  each built a Jacobian and factored the normal equations afresh. On an
  easy solve that was two thirds of all factorisations — the reason a warm
  re-solve cost as much as a cold one: on the rectangle chain both take
  two iterations, then four polish steps. Now the first polish step
  factors the normal matrix and keeps it, and later steps reuse the
  Jacobian and the factors (a chord iteration: the iterate has converged,
  so the Jacobian barely moves). 2D solves and re-solves of one component
  take 38–49% less time, 20 independent rectangles 31% less, a 3D truss of
  240 parameters 36% less and of 780 14% less. The assembly fixtures,
  whose polish takes one step, are level to within 3%, except the
  smallest chain (+14%, 0.133 → 0.151 ms) and the smallest truss (+8%):
  those execute the same polish steps as before, and a variant that took
  the first step by the old code path was as slow, so it is how the
  function compiles, not the work it does. Every corpus metric is
  unchanged.
- The LU factorisation that the diagnosis solves its Gram system with
  (and that is kept for several right-hand sides) took two to three times
  as long as the plain elimination for the same arithmetic: 3.5 ms against
  1.1 ms at 240 unknowns. Its inner loop indexed nested vectors and kept
  the factors in a new vector per column; it now runs over row slices and
  keeps the factors in the eliminated triangle, as LAPACK does, and is
  within a few percent of the elimination. The results are bitwise the
  same (tested against the elimination on a 40 × 40 matrix with over
  twenty row exchanges). The diagnosis benchmarks gain 4–6% where the
  factorisation is a visible share of the work.
- No Jacobian row is finite-differenced any more. The orientation rows of
  `Fixed` and `Lock` were the last ones; they now use the derivative of the
  rotation logarithm, in closed form, where central differences evaluated
  the residual twice per column. The benchmark fixtures hold a single
  constraint of that kind, so their timings do not show the difference.
- The normal equations are accumulated over the non-zero Jacobian entries
  only (bitwise the same result).
- The rigid-pose solver and diagnosis make unknowns only of the bodies a
  system's constraints reference, and the finite-difference rows no longer
  copy every pose per column.
- The diagnosis builds and factors the Gram matrix of the independent rows
  once instead of once per dependent row. With many redundant constraints
  that is the difference between seconds and minutes (a 780-parameter
  system with 255 redundant rows: about 113 s → 2.4 s).
- Grounded bodies decouple what hangs off them: a hub with 40 parts pinned
  to it solves about 6× faster than before the change. Small assemblies
  pay a fixed cost for the shared pipeline (a 5-body chain solves in
  109 µs instead of 66 µs), and the assembly diagnosis is 1.4× to 2.3×
  slower while reporting more.
- Assembly corpus gate on the reference machine: 21.0 s → 1.5 s optimised,
  411 s → 38 s unoptimised. See `benches/BASELINE.md` for per-size numbers.

## 0.1.0 — 2026-11-13

First standalone release, extracted from a larger CAD code base, where it was
MIT OR Apache-2.0 as well.

### Added

- **2D sketch family** — `Sketch` with points, lines, circles and arcs, and
  the constraint set: Fixed, Coincident, PointDistance, LineLength,
  Horizontal, Vertical, Parallel, Perpendicular, EqualLength, Angle,
  EqualRadius, PointOnCircle, PointOnLine, Tangent, CircleCircleTangent,
  Radius, ArcArcTangent, Symmetric, Concentric, Midpoint, Diameter.
- **3D geometric family** — `space3d::SpaceSketch` with points, lines,
  planes, spheres and cylinders, and their incidence / distance / length /
  angle / radius / tangency / symmetry constraints.
- **3D rigid-pose family** — `rigid3d` with per-body 6-DoF
  (translation + quaternion manifold), the Fixed / Coincident / Distance /
  Parallel / Angle / Perpendicular constraint set, analytic point-type
  Jacobian columns, localized per-component solves and a warm-start entry
  point.
- **Shared Newton-Raphson least-squares core** — Tikhonov-regularised normal
  equations with a damped line search; under-constrained systems get the
  minimum-norm step.
- **Rank-revealing diagnosis** — redundant / conflicting /
  partially-redundant classification with a true rank-based DOF count.
- **`serde` feature** — `Serialize`/`Deserialize` on the constraint data
  model, off by default (the core depends only on `glam`).
- **Test corpora** — 2D convergence, 3D geometric, and assembly (rigid-pose)
  corpora with metric gates.
