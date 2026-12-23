# gcs — geometric constraint solver

A standalone geometric constraint solver (GCS): one Newton-Raphson
least-squares core, three constraint families.

| Family | Module | Unknowns | Typical use |
|--------|--------|----------|-------------|
| 2D sketch | [`sketch`](src/sketch.rs) | flat `(x, y)` parameter vector | sketcher constraints + dimensions |
| 3D geometric | [`space3d`](src/space3d) | flat `(x, y, z)` parameter vector | points / lines / planes / spheres / cylinders / cones / tori / circles / arcs / Bézier, B-spline and NURBS curves and surfaces in space, and 2D sketches on workplanes |
| 3D rigid pose | [`rigid3d`](src/rigid3d) | per-body 6-DoF (translation + quaternion manifold) | assembly mate solving, kinematic posing |

## How it solves

Each family reduces to `F(x) = 0` over a parameter vector:

1. the constraint graph is split into connected components, and each
   component is solved on its own (so an edit re-solves only the components
   it touches);
2. in 2D, the equations that only tie one parameter to another plus a
   constant, or to a value (coincidences, fixed points, axis distances,
   horizontal / vertical lines, equal radii, concentric circles, radii and
   diameters), are eliminated first: the parameters they tie are put in
   place and move as one, and only the remaining equations are iterated
   on. An equation that closes a cycle of them is kept and checked like
   any other, and the diagnosis still reads the full system;
   what is left is matched equation to unknown and split into blocks
   (Dulmage–Mendelsohn, then strongly connected components), solved one
   after the other with the earlier ones held — a serial chain becomes a
   string of small solves; a block that fails sends the component back to
   a solve of the whole;
3. residuals and **analytic** Jacobian rows come from the constraint set —
   a CI test keeps every derivative in lockstep with its residual by
   comparing against finite differences; no row is finite-differenced in
   a solve;
4. the step comes from the normal equations `JᵀJ Δx = Jᵀ(−F)` or, where
   those are singular or ill-conditioned (an under-constrained system,
   near-singular geometry), from a rank-truncated QR of `J`: the
   minimum-norm step (the rigid-pose family adds a small Tikhonov term,
   `PoseSolveOptions::lm_lambda`); in a component of 64 unknowns or more it
   is that step by conjugate gradients and a sparse Cholesky factor (and
   where those do not get to it, past 1 000 unknowns, where they got to);
5. the step is taken inside a trust radius (Powell's dogleg): whole while
   it fits, otherwise bent toward steepest descent; a step that does not
   lower the residual is discarded and the radius shrunk. A solve whose
   dogleg runs out of iterations is made once more from its start with
   Levenberg–Marquardt steps, and the nearer end kept;
6. iterate until the RMS residual drops below `RESIDUAL_TOL = 1e-10` (the
   `tolerance` of `SolveOptions` and of `PoseSolveOptions` alike). Far from the origin, where
   that is finer than the coordinates are stored, each equation is held to
   a few rounding units of its own numbers instead, and the solve reports
   `ConvergedToPrecision`. Where no step lowers the residual any more and
   every equation is within what the diagnosis reads as no conflict
   (redundant constraints that disagree a little: numbers saved by another
   system to its own precision, a dimension typed in rounded), the solve
   reports `ConvergedRedundant` and keeps that geometry;

A solve that does not converge reports why in `SolveResult::status`
(`MaxIterations`, `Stalled`, `Singular`, `Diverged`) and, by default, puts
the starting geometry back — per component, so components that did converge
keep their solution. `SolveOptions` sets the tolerance, the iteration limit,
that failure policy, and how many times a solve that does not converge is
started again from elsewhere (`restarts`, none by default):

```rust
use gcs::{FailurePolicy, SolveOptions};

let options = SolveOptions {
    max_iterations: 50,
    on_failure: FailurePolicy::KeepLast, // inspect how far a failed solve got
    ..SolveOptions::default()
};
let result = sk.solve_with(&options);
```

A start drawn far off nearly always solves without restarts: of the 2D
corpus's solvable cases drawn off by 1 to 30 times the size of their parts
(5748 starts), 17 did not, and five restarts solved 15 of those 17. (A solve
whose dogleg runs out of iterations is made once more from its start with
Levenberg–Marquardt steps, with as many iterations again; without that, 27
did not.) A restart finds a
solution, not the one nearest to the start; a flip, a help point and the end of
a drag never restart.

The rigid-pose family follows the same contract: `PoseSolveResult::status`
says why a solve ended, the bodies of a cluster that did not converge are
handed back where they started, and `PoseSolveOptions::on_failure` chooses
otherwise. Joints that form no loop come together from any pose; for loops that
are far from closed `PoseSolveOptions::restarts` tries other starts.

A solve can be given a time, or called off from another thread: `stop:
Stop::after(Duration::from_secs(2))` (or `Stop::new()`, and `stop.stop()` on a
clone of it elsewhere) in its options, made for the call. Told to stop, it ends
`SolveStatus::Interrupted` and puts back what it had not solved, and is neither
restarted nor walked on; never told, it goes as it always did, to the last bit.
It is looked at between the steps and inside the long ones (a factorisation of
a large system, conjugate gradients), so a solve ends within the step it is in.
The 3D sketch and the assemblies (`PoseSolveOptions::stop`) stop the same way.
The time is the standard library's, or a clock the host gives
(`Stop::set_clock`) where there is none: on `wasm32-unknown-unknown` the
WebAssembly binding gives JavaScript's `performance.now()`. A query can be
given one too: `stop.during(|| sk.alternatives(8, 32))` stops every solve in
it, and its long loops between them, and is `None` when it was stopped (so
does a diagnosis, as it eliminates and relates its rows; a
query of a few dozen solves, `alternatives`, takes seconds on a sketch of a
thousand parameters; `benches/BASELINE.md` has what each query costs).

How it scales: the steps and the diagnosis of a large component are sparse, so
they cost about as much per constraint as those of a small one. On the reference
machine a chain of 500 bodies solves in about 20 ms and is diagnosed in 10 to 30,
a 3D truss of 780 parameters solves in about 9 ms, and a 2D chain of 44 rectangles
(792 parameters, 88 left after the elimination) in about 0.7 (see
[benches/BASELINE.md](benches/BASELINE.md)). What is closely knit in three
dimensions fills in and costs more: the diagnosis of that truss takes 70 ms.
Independent components do not compound — 200 separate rectangles (3600 parameters)
solve in about 4 ms.

## Quick start

```rust
use gcs::prelude::*;

let mut sk = Sketch::new();
let p1 = sk.add_point(0.0, 0.0);
let p2 = sk.add_point(3.0, 4.0);

// Anchor p1 at the origin, lock the distance p1→p2 to 5.
sk.add_constraint(Constraint::fix_point(p1, 0.0, 0.0));
sk.add_constraint(Constraint::point_distance(p1, p2, 5.0));

let result = sk.solve();
assert!(result.converged);
```

## Editing a sketch

A sketch is edited in place; nothing has to be rebuilt between solves. The
2D `Sketch` and the 3D `SpaceSketch` have the same editing methods. Entity
ids and constraint indices are stable: removing something leaves its slot
behind instead of shifting what comes after it.

```rust
let width = sk.add_constraint(Constraint::LineLength { line, length: 40.0 });

sk.set_constraint_value(width, 55.0);     // drive the dimension
sk.solve();                               // warm start from where it stands

sk.set_constraint_enabled(width, false);  // now a reference dimension
let current = sk.measure(width);          // what the length is right now

sk.remove_constraint(width);
let gone = sk.remove_entity(line);        // and every constraint on it

sk.validate()?;                           // wrong kinds, dangling references
```

`sk.topology_revision()` changes only when the structure does (something
added, removed, enabled, suppressed or fixed), not when a value or the
geometry changes, so structure-derived data can be cached against it. The
sketches do so themselves, and so does an assembly's `ConstraintSystem`:
each keeps its components and, per component, the layout of its solve and
the ordering of its sparse factorisation while the revision holds, so
re-solving it (or a clone of a solved one) after a dimension edit or a drag
skips that work; the result is the same, bit for bit. (A 3D sketch with
workplanes lays out what it solves together afresh each time.)

A dimension changed by more than a solve can follow is walked there
instead of being jumped to: when the solve that follows
`set_constraint_value` stalls or comes out on another branch, the value is
taken from where the last solve met it to where it was put a step at a
time, halving a step that fails. So is a jump to more than three times the
value or less than a third that arrives moving something against, or far from,
where the dimension's derivatives take it — a row of circles held level and
tangent, a radius made ten times as large, has the next one come out on the
near side of it, and no one constraint changes side; walked, it keeps the far
side. A solve that arrives in one go otherwise is untouched by this. An
assembly solved from its poses walks a large jump of a distance, an angle or a
mate as well, and moves a part whose holds have all moved alike with them
first. What a host sees is that driving a width through zero
now ends where it asked rather than mirrored, and that a value out of
reach leaves the geometry at the furthest it got with the value it asked
for still in place (2D and 3D sketches; see `Sketch::solve`).

A dimension changed and changed back takes a sketch its dimensions
determine back to where it was: within 1e-9 and on the same branch, after
a jump to ten times the value or a tenth of it, or a sweep there and back
(`tests/persistence.rs`, and every dimension of the 2D corpus in
`tests/corpus.rs`; at an exact tangency to about 1e-4). An under-defined
sketch keeps its branch, but its free motions end where the path took
them: a solve moves them as little as it can from where they stand, and
does not remember where they were.

How often a change turns a model over is counted on the three corpora
(`branch_stability` in each; `benches/BASELINE.md`): every dimension of a
case its dimensions determine jumped to ten times and to a tenth of its value
and back, every such case moved far by its holds, every case left free dragged
out and back. A trip that turns over either says so (`BranchFlip`) or does
not:

| | dimension jumps | far moves | drags (frames) |
|---|---:|---:|---:|
| 2D sketches | 12 016: 13 said | 425: 6 said | 43 (1 032): none |
| 3D sketches | 116: none | 60: none | 36 (864): none |
| assemblies | 576: 9 not | 347: none | 15 (360): 2 said |

Of the nine trips of assemblies that turn over without saying, eight are a
link held at a right angle made ten times that, a half turn, where the two
ways round about its hinge line meet, so that from there back either is as
near; the ninth is a drive taken round three times, which `Motion::drive_to`
is for.

An assembly (`rigid3d::ConstraintSystem`) is edited the same way, with
`remove_component` in place of `remove_entity`. It holds no poses, so
`measure` takes them, and a re-solve continues from the last result through
`ConstraintSolver::solve_from`.

A host can give entities and constraints names of its own, which stay theirs
where numbers do not: `sk.compact()` numbers what is left after removals anew,
and a name is kept through it, as through every other edit and through a model
written out and read back. A name is one entity's (and one constraint's) in a
sketch, and goes with what it names when that is removed.

```rust
sk.set_entity_name(line, "base")?;
sk.set_constraint_name(width, "width")?;
sk.compact();
let width = sk.names().constraint_named("width");   // its new index
let which = sk.names().constraint(conflict.suggested()); // a report, by name
```

A 3D sketch names its own and each workplane's sketch its own;
`reported_constraint_name` reads the numbering of its reports. An assembly
names its bodies (`set_component_name`) and constraints.

### Variables

A dimension can be worked out from variables instead of having a number:

```rust
use gcs::constraint::Constraint::VariableValue;
use gcs::Expr;

let w = sk.add_variable(40.0);
let given = sk.add_constraint(VariableValue { variable: w, value: 40.0 });
sk.set_constraint_expression(width, Some(Expr::var(w)));
sk.set_constraint_expression(height, Some(Expr::var(w) / 2.0 - 1.0));

sk.set_constraint_value(given, 55.0);     // drives both
sk.solve();
```

What is given is worked out first and put in as if it had been typed, so a
variable used all over a drawing costs what the numbers would. A variable that
nothing gives is found with the geometry: with the sides of a triangle given
as `a`, `b` and `12 - a - b` the triangle is free to take any shape of that
circumference, and one that stands alone in one dimension is a reading of it.
An expression is `+`, `-`, `*`, `/`, whole powers, roots and the trigonometric
functions over numbers and variables, plain data that is stored with the
sketch; names, units and formulas as text are the host's.

### Offsets

```rust
let wall = sk.add_variable(2.0);
let inside = sk.add_offset(&outline, Expr::var(wall));   // an entity and a constraint each
```

An outline, or one curve by itself, is drawn again at a distance: to the left of
it, the way it runs, where that is positive. The offsets of lines and arcs are
lines and arcs like any other. Those of ellipses and splines are neither, and
are exact all the same: an entity that is the curve at a distance from another
(`add_offset_curve`), with ends, contacts, tangents, curvature and length as any
curve has. Either side can be dimensioned or dragged, or the distance left to be
found. Where the outline goes on smoothly the offset does, at a corner its
pieces go on until they meet, and a piece that there is nothing left of is told
by `SolveStatus::BranchFlip`. By name, it is the edit `add_offset` (the
outline, the distance a number or an expression of variables, names for the
pieces and for their constraints).

### Workplanes

```rust
let top = s.add_workplane([0.0, 0.0, 2.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
let q = s.workplane_mut(top).add_point(1.0, 0.5);        // a 2D sketch, all of it
s.add_constraint(SpaceConstraint::Coincident(
    SpacePointRef::LineEnd(line),
    SpacePointRef::on(top, PointRef::Point(q)),
));
s.solve();
```

A 3D sketch can have planes, each with a 2D sketch on it, and its constraints can
name the points of those. A plane none of them does is solved as its sketch would
be alone, bit for bit; the rest is solved together, with the priorities and limits
of the planes. A report numbers the 3D constraints first and then those of each
plane in turn (`constraint_slot` says which a number is), and the entities the
same way.

```rust
let frame = s.free_workplane(top);                    // where it is: six unknowns
s.add_constraint(SpaceConstraint::Coincident(SpacePointRef::Point(frame), pin));
s.solve();
let pose = s.workplane_pose(top);                     // origin, axes, normal()
```

A plane can be let move: where it is, its origin and how it is turned, becomes
an entity of the 3D sketch (its frame, whose point is the plane's origin), found
by a solve with the rest as the 3D constraints on the points of its sketch have
it, the sketch going with it (and what is drawn on it is under-defined where
the plane can still take it). A drag of a sketch with planes is of all of it: a
handle may be a point of a plane, the 3D constraints on its points are followed,
and a plane that moves turns and slides with them.

### Joints

```rust
use gcs::rigid3d::{Constraint, Coordinate, Frame, Joint};

let (on_base, on_arm) = (Frame::from_axes(p, z, x), Frame::from_axes(q, w, u));
let hinge = assembly.add_constraint(Constraint::joint(base, on_base, arm, on_arm, Joint::Revolute));
let drive = assembly.add_constraint(Constraint::drive(hinge, Coordinate::Angle, 0.0));
assembly.set_constraint_value(drive, 3.5);     // on past a half turn
```

A joint is between a frame on either body, and is what is left free between the
two. Their Z axes run the same way, so a part goes in the right way round from
wherever it is, upside down included. Where it stands is read from its
coordinates (`joint_coordinate`), and those are driven: an angle by any number of
turns, the short way round each time.

```rust
assembly.add_constraint(Constraint::gear(pinion, wheel, [20, 40]));   // two hinges, by their teeth
assembly.add_constraint(Constraint::rack(pinion, slide, 62.8));       // so far along for a turn
```

```rust
assembly.add_constraint(Constraint::limit(hinge, Coordinate::Angle, -1.0, 2.0));
```

A limit takes no freedom away. What a solve takes past an end goes on from there
held to it, and a drive that asks for more than the limit lets it have fails, with
every part where it was.

Gears are given by their teeth, since a pose has angles within a turn and no
count of them: the solve keeps the teeth that are in mesh where it starts, and
follows the angles from there, however far they go and whichever side is driven.

### Mates

```rust
use gcs::rigid3d::{Face, Relation};

let top = Face::Plane { origin: p, normal: up };
let shaft = Face::Cylinder { origin: q, axis: along, radius: 5.0 };
let lies = Constraint::mate(base, top, rod, shaft, Relation::Touch { gap: 0.0 });
assembly.add_constraint(lies);
```

A mate names a face of either body and how the two lie to each other: `Touch` with
a gap, which can be changed like any dimension, `Concentric`, or `Angle`. Which way
round is said and not found: two planes face each other, a cylinder or a sphere is
in front of a plane and outside of what is round, and a `flipped` mate is the other
case of each. A cone (`Face::Cone`, its radius at a point of the axis and the angle
it opens at) lies on a plane by a side, holds a ball in its seat, and takes a taper
of its angle; a torus (`Face::Torus`) rests on a plane, holds a ball in its groove,
and with a tube of nothing is a round edge; both are `Concentric` with what has an
axis. An edge is a cylinder of no radius and a vertex a sphere of none, so
they mate as faces do; and a width mate — a tab centred in a groove — is the middle
of the tab's sides mated to the middle of the groove's walls:

```rust
let groove = Face::middle(left_wall, right_wall).unwrap();
let tab = Face::middle(left_side, right_side).unwrap();
let centred = Constraint::mate(base, groove, slider, tab, Relation::Touch { gap: 0.0 });
```

A gap or an angle may have a range in place of a value — `TouchWithin { min, max }`,
`AngleWithin { min, max }`: what else the mate says holds, the gap is free inside the
range and held at the end it would pass, as a joint limit is, in a solve and in a
drag. An end may be infinite: a ball kept above a floor is a sphere on a plane with
the gap from nothing up. A slot mate is two of these: the pin's axis (a cylinder of no
radius) touching the middle of the slot's walls, and its gap from the end of the slot
within the slot's length.

Two faces can be mirror images of each other in a plane of a third body — two
points, two planes, or two axes, the second the image of the first the same way
round:

```rust
let mirrored = Constraint::symmetric(left, flange_a, right, flange_b, base, middle_plane);
```

Two cylinders also touch across each other (`Relation::Across`): a rod laid on
a rod, the least distance between their axes the sum of their radii and the gap.
`Constraint::tangent(base, top, rod, shaft)` is the touching mate with no gap, by
the name CAD gives it: the radii are those of the faces.

A body can be put in larger or smaller than it is drawn
(`assembly.set_component_scale(bolt, 2.0)`): what the constraints on it draw in
its coordinates — points, frames, faces and their radii, the curves of cams — and
the grips of a drag on it go that many times as far out, while dimensions, gaps,
drives and the pose a `Fixed` holds it at stay as they are. A part drawn once is
put in at any size with its constraints as they are.

### Cams, paths and couplings

```rust
use gcs::rigid3d::Coordinate::{Angle, Z};

let disc = sketch.add_circle(0.4, 0.0, 1.5);          // a 2D sketch's curve
let profile = assembly.add_profile(sketch.curve(disc).unwrap());
assembly.add_constraint(Constraint::cam(cam, face, profile, follower, centre, 0.3));
assembly.add_constraint(Constraint::path(carriage, track, profile, slider, pin));
assembly.add_constraint(Constraint::coupling(shaft, Angle, axle, Angle, 2.5, 0.0));
assembly.add_constraint(Constraint::coupling(screw, Angle, nut, Z, lead / TAU, 0.0));
```

A cam's profile is any curve a 2D sketch has (a line, a circle, an arc, an ellipse,
a spline, an offset of one), drawn in the XY plane of a frame of the cam: a roller of
a radius whose centre is a point of the follower stays that far from it, on
whichever side it is, and a radius of nothing is a knife edge. A path keeps a point
in that plane and on the curve: a pin in a slot. Neither adds an unknown for where
on the curve the point is; the nearest point of the curve is read at each step.
A coupling takes one coordinate of a joint to so many times another, and an
offset: a belt, a linear coupler, a lead screw; gears and racks are couplings with
teeth. A `Motion` follows a coupling turn after turn; a solve reads an angle within
a turn.

### Moving an assembly

```rust
use gcs::rigid3d::{Cursor, Grip, Motion};

let mut motion = Motion::new(&assembly, positions, rotations);
for k in 1..=360 {
    let frame = motion.drive_to(&[(drive, k as f64 * TAU / 360.0)]);
    if !frame.reached {
        break;                                   // it goes no further than frame.values
    }
    let (positions, rotations) = motion.poses();
}
let tip = Grip { body: arm, point: p };
motion.drag_to(&[(tip, Cursor::On { origin: eye, direction: ray })]);
```

A `Motion` goes from pose to pose the way the assembly would, where a solve finds
the poses nearest to where it starts. A drive goes through every value between, by
steps as short as it takes to tell that the constraints change bit by bit (a step
over the place where a linkage all but folds comes out on its other way of being put
together, and is as smooth as any), and where the assembly goes no further it stops
there and says so. A parallelogram pressed flat goes straight on as one. A drag is
the 2D one over the bodies, each measured by how far it goes: a part that nothing
holds trails behind the hand. A cursor can be a line of sight, and the part is then
where it is seen to be under it.

### Sub-assemblies and rigid groups

```rust
use gcs::rigid3d::Frame;

let welded = assembly.add_rigid_group(&[frame, bracket, plate], &positions, &rotations)?;
let at = Frame::new(origin, turn);
let crank = assembly.add_subassembly("crank", &sub, &sub_positions, &sub_rotations, at, true)?;
positions.extend(&crank.positions);
rotations.extend(&crank.rotations);
let pin = assembly.names().entity_named("crank/pin").unwrap();
```

A rigid group is bodies that move as one, each keeping the pose it had against the
others when the group was made. They stay bodies, with their ids, names and poses,
and the constraints on them stay as they were added; a solve takes the group as one
body, six unknowns however many it has, and puts each of them where the group has
it. A diagnosis reads it as one body too: a mate between two of its bodies is
redundant where it holds, and each of them is as defined as the group is.

A sub-assembly is another assembly put into this one, placed by a frame, its names
under its own (`crank/pin`). Put in rigid, it is a rigid group and its constraints
come in suppressed: it is solved as it stands. Put in flexible, its joints work: its
constraints are enforced with the rest. Either way it comes in free, and the
constraints of the assembly place it; what it grounds holds its bodies to each
other. `subassemblies()`, `subassembly_of_body` and `subassembly_of_constraint` read
a report of the assembly back into it: a conflict among its constraints is named
by their slots here, and those are its slots there. Ten rigid sub-assemblies of
fifty bodies each, in an assembly of 501, solve in 0.85 ms where laid out flat they
take 6.8 ms, and are diagnosed in 0.55 ms where flat they take 8.9 ms.

### Patterns, mirrors and groups

A copy is an entity of its own that stays the image of another. One per
instance makes a pattern:

```rust
use gcs::By;

for k in 1..6 {
    let by = By::Turn { about: centre, angle_rad: f64::from(k) * step };
    let (hole, turned) = sk.add_copy(seed, by);
}
let (other_half, _) = sk.add_copy(half, By::Mirror(axis));
let (next, _) = sk.add_copy(seed, By::Move { from, to, times: 1.0 });
sk.add_rigid(&outline);                   // from here on it moves as a whole
```

Any of them can be dimensioned or dragged, and the others follow, the original
too. The angle of a turn is a dimension, which can be an expression of a
variable; a move is so many times the way between two points, the ends of a
guide line, say, that has dimensions of its own. A rigid group keeps the shape
it was drawn with and has the three freedoms of a body, however many entities
it has: of two hundred lines, a frame of a drag takes 2 ms.

## Dragging

An under-constrained sketch is dragged in a session: the cursor is a soft
target, the constraints stay hard.

```rust
let drag = sk.begin_drag(&[sk.line_end(right)]);
let frame = sk.drag_to(&drag, &[(6.0, 4.0)]);   // once per frame
assert!(frame.reached);                          // the cursor was within reach
let result = sk.end_drag(drag);                  // a precise solve on release
```

Every frame takes the shortest motion among those the constraints leave
free — the null space of the Jacobian where the geometry stands — that
brings the dragged points as near their cursors as those motions allow, and
then re-solves the components the drag touches, so the constraints are met
exactly and nothing else moves further than that asked. Pinning the point
at the cursor instead would add two equations, which a sketch with fewer
free motions cannot take (a one-degree-of-freedom linkage cannot be dragged
at all that way); writing the cursor into the point's parameters and
re-solving keeps the constraints but does not follow the cursor, and a
closed drag loop then ends in another configuration.

Several points may be dragged at once. A point no constraint touches
follows its cursor exactly; one the constraints hold does not move and
costs no solve. `DragFrame` reports the status, residual and iterations of
the frame's solves, how far the handles ended up from their cursors
(`tracking_error`) and whether they arrived (`reached`): a cursor the
constraints cannot reach leaves the geometry at the nearest configuration
the frame found rather than deformed toward it. The session's state lives
in the sketch and the token borrows nothing, so a drag can be diagnosed
while it runs; beginning a drag ends any drag already running.

The predictor's linear algebra is sparse, so a frame of forty free
rectangles in one component (642 parameters) takes about a quarter of a
millisecond; where the constraints make the corrector iterate, a frame
costs what those solves cost (see `benches/BASELINE.md`). A frame can be
held to a budget: `sk.begin_drag(&[p]).within(15)` gives each frame 15
Newton iterations, after which it takes no further step toward the cursor
and stops where the last one left it, on a solution, catching up over the
frames that follow (on a grid of 800 parameters, 34 ms a frame without a
budget, 8 ms with that one, the point at most 0.003 behind the cursor).
The budget is in iterations, not time, so that a drag is the same on every
machine and in WebAssembly.

A 3D sketch is dragged the same way: `space.begin_drag(&[point])`, then
`space.drag_to(&drag, &[Cursor::At(p)])` frame by frame, or with
`Cursor::On { origin, direction }`, the line under a pixel, how far along it
being up to the sketch; `end_drag` solves once more (not yet with
workplanes).

How much each entity would rather not move is `set_entity_weight(id, w)`
(one by default): a frame minimises `Σ (weight · distance)²` over the
entities, so one of twice the weight moves a quarter as far for the same
gain — heavy for an external reference, light for geometry just drawn. A
weight is not a hold (only `fix_param` is) and `solve()` does not read it,
so the solutions of a sketch do not change with it.

`tests/drag.rs` holds the scripted drags this is measured on (a rectangle
corner, a four-bar linkage, a chain of tangent circles, 200 entities in one
component).

A drag will not turn the geometry inside out. Every constraint that has a
side to be on — which side of its line a circle is tangent, whether an
angle's line runs along the angle or against it, which way round a
horizontal line runs, whether the radius of a circle that touches something
is positive — contributes a sign, and a drag holds the configuration to the
signs it started with: a step that would cross over is shortened, and when
even the shortest step would, the frame puts back the last configuration on
this side and reports
`SolveStatus::BranchFlip`. The constraints are satisfied either way, so
such a frame still counts as converged. A solve reports the same status
when a dimension change comes out mirrored, and keeps the solution it
found.

To put a constraint on its other side on purpose, `sk.flip(c)`: a tangency
goes to the other side of its line, a horizontal or vertical line points
the other way, the second line of an angle, a parallel or a perpendicular
runs the other way round, a symmetric pair changes sides — and every other
constraint keeps the side it is on. A second flip undoes the first. When
the other side cannot be reached without turning something else over (one
side of a rectangle cannot point the other way on its own), the sketch is
left as it was and the result says `BranchFlip`; a constraint with no side
(a distance, a coincidence) gives `None`. A branch that no constraint has a
side for — which way a four-bar linkage is put together — is crossed with
`sk.flip_turn(a, b, c)`, which turns three points the other way round: `c`
to its mirror image across the line through `a` and `b`. Several flip
together with `sk.flip_all(&[top, bottom])` (a rectangle turned through
zero width), and `sk.sides()` is a snapshot of every side, to keep with the
document and put back with `sk.restore_sides(&sides)` after a solve from
rough geometry has turned something over.

Where a sketch has several solutions that no side tells apart — the two
crossings of a line and a circle, the two tangents from a point — a solve
finds the one nearest the geometry as it is drawn. To have another, give a
help point: `sk.solve_near(point, at)` solves from `point` put at `at`.

A 3D sketch flips a line held parallel to a line, to a direction or along a
plane's normal with `SpaceSketch::flip(c)`. In an assembly the alignment of
two faces is part of their mate (`flipped`): set it, and a solve from any
pose puts them that way.

```rust
if let Some(result) = sk.flip(tangency) {
    if result.status != gcs::SolveStatus::Converged {
        // grey out "flip": it would turn something else over
    }
}
```

Nor will a drag pull a linkage through the end of its reach. Where the
dragged points lose a direction of motion — an arm pulled straight, a
four-bar at a dead point — the geometry could come off on either side and
no constraint says which, so a frame stops a little short of that edge,
slides along it while the cursor moves round outside, and bends back the
way it came when the cursor returns. Those frames report `reached` false:
the cursor is out of reach, nothing failed.

## Soft constraints

A constraint can be a wish rather than a requirement:

```rust
sk.set_constraint_priority(equal_length, 1);   // 0 (the default) must hold
let result = sk.solve();
result.satisfied_level;                        // 1 if the wish fitted, else 0
```

Level 0 has to be satisfied; a higher level gives way to every level below
it. A solve takes the levels in turn — level 0 on its own, then each level
added to the ones below, each warm-started from the solution of the last —
and stops at the first level it cannot meet, leaving the geometry where the
level below put it. So a sketch can ask for something that may not be
possible without its solve failing, and `satisfied_level` says how far it
got. Levels need not be consecutive; a sketch with none solves exactly as
before and reports level 0. To a drag, a dimension of a level above zero is
weak, as an unlocked dimension is in a sketcher: it gives way to the cursor
and, when the drag ends, takes the value it measures; everything else is
kept while the drag runs.

A 3D sketch has the same levels (`SpaceSketch::set_constraint_priority`), and
its dimensions can be ranges as a 2D sketch's can
(`SpaceSketch::set_constraint_limits`); with workplanes, the levels of the 3D
constraints and of the sketches of the planes they name points of are one
scale.

## Degrees of freedom and diagnosis

`sk.diagnose()` runs a sparse, rank-revealing elimination per connected
component and reports:

- `dof` — the true degrees of freedom (free parameters − Jacobian rank);
- `redundant` / `conflicting` / `partially_redundant` constraint indices: of
  several that repeat or contradict each other, the one that was added last;
- `dependency_groups` — for each dependency, every constraint taking part
  in it (not just one representative).

It can be asked before the first solve. Whether a dependent constraint
agrees with the others is only sure on a solution: a distance of 5 with
a horizontal 3 and a vertical 4, drawn anywhere but on the 3-4-5
triangle, disagrees with them to first order just as a distance of 10
would. So a connected component that reads as conflicting where it
stands is solved first, on a copy, and read where that solve leaves it:
the first is redundant, the second still conflicting (its solve fails
and gives the drawn geometry back). The sketch is not moved; a real
conflict costs one failed solve of its component more. The 3D sketch and
`rigid3d::diagnose_assembly` do the same.

`sk.status()` turns that into one state per entity and per constraint,
for a UI to colour by: each entity is `WellDefined`, `UnderDefined`,
`Singular` (a constraint on it depends on others only where the geometry
stands, as at an exact tangency: at a witness configuration with the same
relations it is independent), `OverDefined` (a redundant constraint on
it), `Unsolved` (a constraint on
it not met, in a component not at a solution) or `Conflicting` — the most
serious that applies — and each constraint `Met`, `Singular`, `Redundant`,
`PartiallyRedundant`, `Unmet`, `Conflicting` or `Inactive`. Every member of
a conflicting dependency is `Conflicting`, not only the representative the
diagnosis names. Whether a constraint is met is read where the geometry
stands, so a sketch not solved yet shows `Unmet` and `Unsolved`, and
`Conflicting` only where a solve fails too. The 3D sketch has the same `status()`; a plane's normal
length and a cylinder's axis-point slide are how they are stored, not
freedoms; `rigid3d::assembly_status` gives the same per body and per
mate slot. A constraint is `Redundant` only if it could be taken out
alone without freeing anything.

```rust
use gcs::EntityStatus;

let status = sk.status();
for id in status.entities_in(EntityStatus::UnderDefined) {
    // highlight entity `id`: it can still move
}
```

`sk.freedoms()` says how each entity can still move: per entity the
motions left to it while the rest may move along (empty exactly when the
status is not under-defined) and those left with everything else held,
each one `Translate { direction }`, `Rotate { center }` (3D:
`Rotate { axis, point }`, `Screw { .. }`), `Resize { what }` for a length,
radius or arc sweep, or `Other { velocity }`. `SpaceSketch::freedoms` and
`rigid3d::assembly_freedoms` do the same; for an assembly body the motions
with its neighbours held are the joint its mates leave it (a turn about
an axis, a slide, a ball joint).

```rust
use gcs::Motion2;

if let Some(Some(freedom)) = sk.freedoms().get(line) {
    for motion in &freedom.motions {
        if let Motion2::Rotate { center } = motion {
            // draw a turn arrow about `center`
        }
    }
}
```

`sk.dof()` is that same rank-based number, and `sk.mobility()` tells which
individual parameters can still move. `sk.structural_dof_estimate()` is the
cheap count (free parameters − equations); it is exact only when all
equations are independent.

The 3D family discounts storage parameters that are not physical freedoms
(a plane has four for three, a cylinder seven for five).

A driven (reference) dimension is measured, not enforced:
`sk.measure_constraint(&c)` reads one that is not in the sketch, and
`sk.sensitivities(&c)` says how it follows the driving dimensions — `(index,
∂m/∂v)` for each it depends on — or `None` when the constraints leave it
free.

`sk.alternatives(8, 32)` gives other solutions of a sketch its dimensions
define, the nearest first: the other way a four-bar goes together, a triangle
turned over. (All of them are not offered: they combine, every line of a
rectangle able to point the other way, and are many.)
`SpaceSketch::alternatives` does the same for a 3D sketch, and
`rigid3d::assembly_alternatives` for an assembly (the other way a linkage
goes together); a plane or an axis stored the other way, or a rotation as its
negative, is no other solution.

`sk.derivatives()` is the same for every parameter at once: how far each moves
per unit change of each dimension, by the implicit function theorem, or `None`
for one that is not determined; each component is factored once. On the 2D
corpus 17 225 of them are what central differences of solves give, to 3e-8.
`SpaceSketch::derivatives` is the same of a 3D sketch (the parameters of its
workplanes' sketches after its own), `rigid3d::assembly_derivatives` of an
assembly at a pose: per body, how fast it moves along X, Y and Z and turns
about its own axes per unit change of each dimension and drive.
`sk.solve_variants(&variants, &options)` solves a batch of dimension values,
each on a copy (side by side with the `rayon` feature, the same to the last
bit): for optimising a design, or sampling one for training.
`SpaceSketch::solve_variants` and `rigid3d::assembly_solve_variants` do the
same of a 3D sketch and of an assembly, and the query `variants` of a request
of any family.

`sk.construction()` says how a sketch is built as a solve takes it, block by
block: each point that two lines or circles put in place (and of how many
points they meet in, the one a solve takes being the nearest to where it
stands), each unknown one equation fixes by itself, and each part solved
otherwise; when nothing is, the sketch is a construction, point by point, as
with ruler and compass.

`sk.auto_dimensions(None)` suggests dimensions that would define the
sketch fully as it stands (each set to what it measures, nothing
redundant): radii, lengths, and the x and y distances of points from a
datum. Add the ones you want. `SpaceSketch::auto_dimensions` does the same in
3D, and `rigid3d::assembly_auto_dimensions` of an assembly at a pose: a drive of
each coordinate of each joint, a body held where it is, and distances from
points of a body to those of one that is held.

`sk.what_if()` answers "what would this constraint do?" before it is
added: `probe.would_add(&c)` gives the verdict the diagnosis would give
with it (`Independent`, `Redundant`, `PartiallyRedundant`, `Conflicting`)
and how many freedoms it would take, by diagnosing the components it
joins with it added and comparing with their diagnosis without it, which
the probe keeps. An answer that would be `Conflicting` is checked as the
diagnosis checks one, by a solve of those components with it, on a copy:
on one component of 800 parameters a redundant answer takes 0.8 ms and a
conflicting one 3.5 ms (release, x86-64).

```rust
use gcs::Verdict;

let probe = sk.what_if();
if probe.would_add(&candidate).verdict == Verdict::Conflicting {
    // grey out the tool: it would over-constrain the sketch
}
```

`sk.conflicts()` says what to take out when the sketch cannot be solved:
for each connected component that does not solve from where it stands,
minimal sets of constraints that cannot all hold while any one of them
could go, found by solving copies with constraints taken out (a deletion
filter, newest first), each listed newest first — the first is the
suggestion. It also finds conflicts the linear diagnosis cannot see (two
distances too short to bridge two fixed points). A solve that only
succeeds by collapsing geometry does not count. A solve that stalls where
the geometry stands — a relation with no slope there, such as two
coincident points given a distance — is tried again from a start nudged
off it, so a start like that is not reported as a conflict (the sketch's
own solve still stalls there: separate the points first).
`SpaceSketch::conflicts` and `rigid3d::assembly_conflicts` do the same.

`sk.infer(Tolerances::default())` reads what a rough drawing means: the
relations it nearly has (corners nearly joined, sides nearly level, a circle
nearly touching a line or where it goes on, the axis of an ellipse nearly
upright, a point nearly at a focus, a spline leaving a line the way it runs,
features nearly mirrored in a centre line, ...), each with a confidence, as
constraints that can be added all at once and then solve, repeating and
contradicting nothing; for a sketch a model wrote with coordinates a little
off, or one read from a scan. How near is a share of what is related, or a
length of its own (`Tolerances::screen`: a pixel of the view it was drawn in).
`SpaceSketch::infer` does the same in 3D (points together, lines along the
axes, parallel or square, points on planes, lines and spheres, ...).

`sk.advise()` says what is wrong and what would mend it, for a host that is to
act on it: each conflict with the value each of its dimensions would mend it at
(what the rest make it) and the constraints that could go, each redundant
constraint, and the dimensions that would define a sketch that can still move.
`SpaceSketch::advise` gives the same of a 3D sketch (a dimension of a
workplane's sketch among those it mends), `rigid3d::advise_assembly` of an
assembly at a pose (the bodies that can still move named, with the drives and
dimensions that would define it). The `advise` query of the agent requests gives the fixes as edits to
make as they are.

For assemblies, `rigid3d::diagnose_assembly` is the same diagnosis over six
columns per body, the constraints reported by slot as in the sketches, and
`rigid3d::assembly_mobility`
tells which of each body's six coordinates can still move.

## Features

- `serde` — derive `Serialize`/`Deserialize` on the constraint data model
  of all three families. Off by default: the core depends only on `glam`.
- `rayon` — solve the connected components of a system on several threads
  (rayon's global pool, or the pool the call runs in). The results are
  bitwise those of the sequential solve. It only pays when there is much
  to share out: consecutive components are grouped into one task per 96
  equations (at most one per thread, each with about the same number of
  equations), and a system of fewer than 192 equations is solved on the
  calling thread as before. One large component is not split: a sketch
  that is a single connected component solves no faster. Off by default.

## Constraint catalog (summary)

- **2D** (54): Coincident, Fixed, PointDistance, DistanceX, DistanceY,
  PointLineDistance, PointCircleDistance, CircleLineDistance,
  CircleCircleDistance (the three to the near or the far side of each
  circle), HorizontalPoints, VerticalPoints, LineLength,
  Horizontal, Vertical, LineAngle, Parallel, Perpendicular, Collinear,
  EqualLength, LengthRatio, Angle, PointAngle (at a vertex, between the
  directions to two points), EqualAngle, ArcAngle (an arc's central angle),
  EqualRadius, PointOnCircle,
  PointOnLine, Tangent (line–circle), CircleCircleTangent, Radius,
  ArcArcTangent, Symmetric, SymmetricPoint, Concentric, Midpoint, Diameter,
  Centroid (a point the weighted mean of others, planegcs's
  CenterOfGravity); of an ellipse or a hyperbola, MajorRadius, MinorRadius,
  EqualMajorRadius, EqualMinorRadius; of two parabolas, EqualFocalLength. A
  focus of an ellipse, a hyperbola or a parabola is a point like any other
  (`PointRef::Focus`), so a conic is drawn through its foci with a
  coincidence. Between two curves at a point of each, TangentAt,
  NormalAt, AngleAt, EqualCurvatureAt, EqualCurvatureRateAt (with the
  other three, a joint smooth to the third order, G3), or along one between two of its
  points, CurveLength; DerivativeAt holds a curve's derivative at a point of
  it to a handle, a point the way and as far as it goes. The points of those
  are ends of lines, arcs and
  splines or *contacts* (`Sketch::add_contact`): points that live on a line,
  a circle, an ellipse, a hyperbola, a parabola, an arc or a B-spline and
  slide along it, or between
  its ends with BetweenEnds; `Sketch::add_spline_through` puts a spline
  through fit points, contacts with their places on it held, and the curve
  goes where they are put; `Sketch::add_spline_handles` one with a handle at
  each, which bends the curve there as it is moved, given a length or an
  angle; `Sketch::add_closed_spline_through` a closed one, held as smooth
  where it closes as anywhere. `Spline::with_knot` and `Spline::elevated`
  make a spline over with a knot more or a degree more, the curve where it
  was; `Spline::fitted` fits one to samples within a tolerance. Any
  dimension can be a range instead of a value
  (`Sketch::set_constraint_limits`), or have an expression of variables for it
  (`Sketch::set_constraint_expression`); VariableValue is the dimension of a
  variable. Copy keeps an entity the mirrored, moved or turned image of
  another, Rigid a group of them one body. Offset keeps a curve at a distance
  from another; of two lines with their ends free it is the signed distance
  between them (`Constraint::line_distance`).
- **3D geometric** (57): point / line / plane / sphere / cylinder / cone /
  torus / circle / arc / Bézier or B-spline / NURBS curve / Bézier patch or
  B-spline / NURBS surface incidence, distances
  (point to point, line or plane, line to line, plane to plane, and a signed
  one from any surface), length / angle / radius families, the
  angle of the axis of a cylinder, a cone or a torus to a direction, tangency,
  symmetry about a line or a plane, midpoint; a spline's control points are
  points like any other. Any dimension can be a
  range instead of a value (`SpaceSketch::set_constraint_limits`), or have an
  expression of variables for it (`SpaceSketch::set_constraint_expression`);
  VariableValue is the dimension of a variable. Copy keeps an entity the
  image of another, mirrored in a plane, moved, or turned about a line
  (`SpaceSketch::add_copy`), as many equations as the entity has freedoms.
- **3D rigid pose** (19): Fixed (± orientation), Coincident, Distance,
  Angle, Parallel, Perpendicular, Concentric, PointOnPlane, Lock; Joint
  (revolute, prismatic, cylindrical, ball, planar, universal, screw), Drive, the
  value of a joint's coordinate, Limit, the range it stays in, and Gear, Rack
  and Coupling (a belt, a linear coupler, a lead screw: any two coordinates by a
  ratio) between two joints; Mate between two faces (planes, cylinders, spheres,
  cones, tori): touching or a gap apart, two cylinders across each other,
  concentric, at an angle, within a range; Symmetric, two faces mirror images
  about a plane; Cam, a roller or a knife edge on a curve in a plane of another
  body, and Path, a point along one. A body can carry convex shapes (balls,
  capsules, cylinders, boxes, convex hulls) and, for a part that is not
  convex, a closed mesh of triangles (`ConstraintSystem::set_shapes`):
  `rigid3d::interference` names the bodies that go into each other, or come
  nearer than a gap, `rigid3d::clearance` says how far apart two are (or how
  far into each other), and a `Motion` told to (`stop_at_contact`) stops a
  drive or a drag where they touch.

## Examples

`cargo run --example <name>`; `cargo test` builds them all, so they keep up with
the API.

| Example | What it shows |
|---|---|
| [`rectangle`](examples/rectangle.rs) | a 2D sketch drawn roughly, dimensioned and solved; a dimension driven; a repeated dimension (redundant) and a contradicting one (a conflict, and what to take out) |
| [`drag`](examples/drag.rs) | a drag session on an under-defined 2D sketch, the cursor out of reach |
| [`workplane`](examples/workplane.rs) | a 3D sketch with a 2D sketch on a plane, 3D constraints on its points, one numbering of the reports |
| [`four_bar`](examples/four_bar.rs) | an assembly of four bodies and hinges, its crank driven a whole turn |
| [`solve_log`](examples/solve_log.rs) | a solve logged to a file and replayed to the last bit (`--features serde`) |
| [`editor`](examples/editor.rs) | an editor's session: the host's ids as names, a solve and the state after each edit, a conflict and its fixes, a drag and its undo, a deletion and `compact` (run by `cargo test`; [`docs/EMBEDDING.md`](docs/EMBEDDING.md) walks through it) |

## Using it from an application

The solver knows nothing about a host's element ids, features, BRep or
documents: a host translates its own model into `Constraint`s (and the 3D and
assembly equivalents), solves, and reads the geometry and the reports back.
[`docs/EMBEDDING.md`](docs/EMBEDDING.md) is a guide to keeping a sketch in gcs
while a user edits it (ids, what to show, drags, undo, deletion, saving);
[`docs/FROM_PLANEGCS.md`](docs/FROM_PLANEGCS.md) maps planegcs's primitives
and constraints to gcs, with a translator of its JSON
(`bindings/wasm/planegcs.mjs`), checked against planegcs.

A constraint is checked as it is added: one that refers to what is not there
(or was removed, or is of another kind) or has a value that is not finite is
refused, so a model built through its methods is always one to solve and no
solve or query of it panics. `add_constraint` panics with such a constraint,
as indexing a slice past its end does; a host that adds what a user gave it
calls `try_add_constraint`, which says what is wrong (`check_constraint` asks
without adding). Calls that can say no — `false`, `None` — say it to an id or
an index that is not there. The crate docs ("What is not there") list what
still panics.

### Other languages

`gcs::interchange::request` answers a request with JSON in and JSON out (a
solve, a diagnosis), for every family. The bindings in `bindings/` answer it
through `gcs_host::request`, which also edits a model of any family and asks
about it, by name, in one call: what a program that writes models (an agent, a
model) needs. Every entity, body and constraint can be called by the name it
is given, a text in a constraint is what has that name, the answers call
everything that has a name by it, and a list of edits is made whole or not at
all:

```json
{ "format": "gcs", "version": 1, "request": "edit", "edits": [
    { "edit": "add_point", "name": "p", "x": 0, "y": 0 },
    { "edit": "add_point", "name": "q", "x": 3, "y": 1 },
    { "edit": "fix", "entity": "p" },
    { "edit": "constrain", "name": "d",
      "constraint": { "PointDistance": { "p1": { "Point": "p" }, "p2": { "Point": "q" }, "distance": 5 } } },
    { "edit": "solve" } ] }
→ { …, "answer": "edited", "model": { … },
    "results": [ { "entity": "p" }, { "entity": "q" }, {}, { "constraint": "d" }, { "outcome": { … } } ] }

{ "format": "gcs", "version": 1, "request": "query", "model": { … },
  "queries": [ { "query": "conflicts" }, { "query": "freedoms" }, { "query": "describe" } ] }
```

The edits of a 2D sketch add points, lines, circles, arcs, ellipses, pieces of
hyperbolas and parabolas, contacts and variables, constrain, remove, set values, limits, priorities, weights and
names, fix and unfix, solve, flip, solve near a point, drag (handles and a
cursor for each, frame after frame, in one edit: a request holds no session,
and the same one comes out the same to the bit) and compact; the queries
describe the sketch and ask its freedoms, diagnosis, status, conflicts, what a
constraint would add, what one measures, sensitivities and dimensions that
would define it, and advice: each problem with its fixes, as edits
(`gcs_host::agent`). A model's `family` says which edits there are; an edit
request with `"family": "space"` and no model starts a 3D sketch, whose 2D
sketches on workplanes are edited inside it, a workplane called by its number
or by its name:

```json
{ "format": "gcs", "version": 1, "request": "edit", "family": "space", "edits": [
    { "edit": "add_line", "name": "post", "from": [0, 0, 0], "to": [0.2, 0.1, 4] },
    { "edit": "add_workplane", "name": "top", "origin": [0, 0, 5], "normal": [0, 0, 1], "x_axis": [1, 0, 0] },
    { "edit": "workplane", "workplane": "top", "edits": [
        { "edit": "add_line", "name": "beam", "x1": 0, "y1": 0, "x2": 3, "y2": 0.2 },
        { "edit": "constrain", "constraint": { "Horizontal": "beam" } } ] },
    { "edit": "constrain", "name": "joint", "constraint": { "Coincident": [
        { "LineEnd": "post" },
        { "OnWorkplane": { "workplane": "top", "point": { "LineStart": "beam" } } } ] } },
    { "edit": "solve" } ] }
```

and `"family": "assembly"` an assembly: bodies added with a position and a
rotation, grounded, related by joints and mates whose bodies (and the joint a
drive works on) are called by name, driven and solved; moved the way it moves
(`rigid3d::Motion`) by the edits `drive` (values taken frame after frame, one
motion for all of them) and `drag` (bodies taken by points of them), each frame
with the poses if asked for. A 3D sketch is dragged the same way. The query
`evaluate`, of any family, is what `interchange::evaluate` says of the model
(converged, the freedoms left, redundant, conflicting, fully defined, and how
like a reference a 2D sketch is): what a reward for what writes models is
made of; `variants` solves a batch of dimension values on copies. The bindings:

- **C** (`bindings/c`, `gcs.h`): `char *gcs_request(const char *)` and
  `void gcs_free(char *)`, and `const char *gcs_version(void)` to compare with
  the header's `GCS_VERSION`; `cargo build -p gcs-c --release` makes a shared
  and a static library.
- **WebAssembly** (`bindings/wasm`), for JavaScript and TypeScript, made with
  `wasm-bindgen` (the commands are in `bindings/wasm/src/lib.rs`, with the
  profile `wasm`: 5.0 MB, 1.5 gzipped; `bindings/wasm/test.mjs` runs it in
  Node). It solves as a native build does, to the last bit: the functions a
  platform's C library rounds its own way are the `libm` crate's everywhere,
  and `bindings/wasm/agreement.mjs` compares 67 solves of the 2D corpus with
  a native build's, every number. A `Sketch` class that is built,
  constrained, solved, diagnosed, flipped and dragged a call at a time; a
  `SpaceSketch`, a 3D sketch with its workplanes, the same; an `Assembly`
  whose bodies a `Motion` drives and drags frame by frame (`beginMotion`,
  `driveTo`, `dragTo`); and `request(text: string): string`. Each class also
  takes one edit or query of a request at a time (`edit`, `query`), by name or
  number: what it has no call for, splines through points, offsets, copies,
  rigid groups, expressions, advice. Points, constraints, options and results
  are plain objects in the JSON of `gcs::interchange`, with TypeScript types:

  ```js
  const sk = new Sketch();
  const line = sk.addLine(0, 0, 4, 1);
  sk.addConstraint({ Fixed: { point: sk.lineStart(line), x: 0, y: 0 } });
  sk.addConstraint({ Horizontal: line });
  sk.solve();                                // { converged: true, … }
  const drag = sk.beginDrag([sk.lineEnd(line)], 30);  // 30 iterations a frame
  sk.dragTo(drag, [3, 2]);                   // { reached: false, tracking_error: 2, … }
  sk.endDrag(drag);
  sk.pointCoords(sk.lineEnd(line));          // [3, 0]: it stays level
  ```

  A call given what does not fit the sketch (an id past the end, a point of
  the wrong kind of entity, a constraint on what is not there, a number that
  is not finite) throws an `Error` that says what is wrong, and changes
  nothing: the checks are in `bindings/host` (`gcs-host`), for every binding
  to share, so that no call panics on what a host gives it.
- **Python** (`bindings/python`, the package `gcs`), made with PyO3 and
  maturin: one wheel for CPython 3.9 on (the stable ABI), the same
  `Sketch`, `SpaceSketch`, `Assembly` and `Motion` with Python's names, the
  same `request`. Points and constraints are dicts, results dicts the package
  types (`SolveResult`, `DragFrame`, `DriveFrame`, … as `TypedDict`s, with a
  stub of the classes); a call that does not fit raises `ValueError`.

  ```sh
  cd bindings/python
  uvx maturin build --release --out dist
  uv run --no-project --with dist/*.whl --with pytest pytest tests
  ```

  ```python
  import gcs
  sk = gcs.Sketch()
  line = sk.add_line(0, 0, 4, 1)
  sk.add_constraint({"Fixed": {"point": sk.line_start(line), "x": 0, "y": 0}})
  sk.add_constraint({"Horizontal": line})
  sk.solve()                                 # {'converged': True, ...}
  drag = sk.begin_drag([sk.line_end(line)], budget=30)
  sk.drag_to(drag, [(3, 2)])                 # {'reached': False, 'tracking_error': 2.0, ...}
  sk.end_drag(drag)
  sk.point_coords(sk.line_end(line))         # (3.0, 0.0)

  asm = gcs.Assembly()
  base, arm = asm.add_body(), asm.add_body()
  asm.ground(base)
  frame = {"origin": [0, 0, 0], "rotation": [0, 0, 0, 1]}
  hinge = asm.add_constraint({"Joint": {"body1": base, "frame1": frame,
                                        "body2": arm, "frame2": frame, "joint": "Revolute"}})
  motor = asm.add_constraint({"Drive": {"joint": hinge, "coordinate": "Angle", "value": 0}})
  motion = asm.begin_motion()
  asm.drive_to(motion, [(motor, 1.5)])       # {'reached': True, ...}
  asm.pose(arm)["rotation"]                  # a turn of 1.5 about z
  ```

### For agents: an MCP server

The Python package has a server of the Model Context Protocol, so that an
agent (Claude, or any MCP client) builds, solves and asks about 2D sketches, 3D
sketches and assemblies as tools: `python -m gcs.mcp`, or `gcs-mcp` where the
package is installed. It needs nothing but the package and speaks over standard
input and output, or with `--http` (`--host`, `--port`, `--path`) over the
protocol's streamable HTTP at `http://127.0.0.1:8000/mcp`: a session for each
client that initializes, a page of another origin refused. It holds models by
name while it runs (over HTTP, a client's for as long as its session lasts).
Its tools are
`new_model` (of a family: `sketch`, `space` or `assembly`), `edit_sketch`,
`edit_space` and `edit_assembly`, `query_sketch`, `query_space` and
`query_assembly` (the edits and queries above, each with the JSON Schema of its
family's, made from the solver's own types), `constraint_kinds` (every
constraint of a family, with its fields and what it asks for), `get_document` /
`load_document` and `list_models`. A client is told where it is, for instance:

```json
{ "mcpServers": { "gcs": { "command": "gcs-mcp" } } }
```

(`claude mcp add gcs -- gcs-mcp` for Claude Code.) An agent gives what it adds
a name and calls it by that name; a list of edits that cannot be made whole
makes nothing, and says which edit and why; `conflicts` names the constraint to
take out when a solve does not converge. A request may be given a time,
`"seconds": 10`, for all it asks: past it the answer is `"interrupted"`, with
where it ran out and the answers to the queries before it, and no edit is made.
The server gives each call a minute, and a solve half that.

### Curves taken out of a sketch

`Sketch::curve(id)` gives a curve of the sketch (a line, a circle, an arc, an
ellipse or an arc of one, a piece of a hyperbola or a parabola, a spline, an
offset) owned, to keep and evaluate
without it (`gcs::curves::Curve`, serde with the `serde` feature): `at(t)` its
point, `C'` and `C''`; `range()`, `is_closed()` and `breaks()`; `nearest(p)`
the parameter of its point nearest to `p` within its range; `extremes(n)` where
it runs across a direction, what a face across it rests on. It is evaluated by
the code the solver evaluates it by. A cam in a dynamics code takes its profile
so.

### Curves of the host's, construction and external geometry

```rust
use std::sync::Arc;
use gcs::curves::{CurveSource, Jet};

#[derive(Debug)]
struct Flank { base: f64 }                    // the host's curve
impl CurveSource for Flank {
    fn at(&self, t: f64) -> Jet { /* C(t), C'(t), C''(t) */ }
    fn range(&self) -> (f64, f64) { (0.0, 1.2) }
}

let flank = sk.add_host_curve(Arc::new(Flank { base: 20.0 }));
let touch = sk.add_contact(flank, (23.0, 1.5));
sk.add_constraint(TangentAt { a: PointRef::OnCurve(touch), b: PointRef::LineStart(line) });
let (crossing, _, _) = sk.add_intersection(flank, pitch_circle, (21.5, 4.0));
sk.set_construction(pitch_circle, true);
sk.set_external(model_edge, true);
```

A curve of the host's is evaluated by the host: an edge of its kernel, an edge
projected into the sketch, a curve of a kind gcs has not. It has no parameters of
its own and is where the host has it; a contact on it is a point that slides along
it, and everything at a point takes it as it takes the sketch's own curves (a point
on it, a tangency, a normal, an angle, a curvature, an offset of it). The host gives
its point and first two derivatives at a parameter, its range, and whether it closes.
A file keeps the entity without the callback, which `set_host_curve` gives back.
Construction marks what is drawn to help; external what is the host's geometry
brought in, held where it is; `add_intersection` is where two curves cross. Run
`cargo run --example host_curve`.

### Files and solve logs

With the `serde` feature, `gcs::interchange` writes a system as a versioned JSON
document, and logs a solve so that it can be made again:

```rust
let (result, log) = SolveLog::sketch(&mut sk, Call::solve(SolveOptions::default()));
if !result.converged {
    std::fs::write("solve.json", log.to_json()?)?;   // the system, the call, what came of it
}
```

`gcs-replay solve.json` (`cargo install gcs --features serde`) makes the solve
again, says whether it came out the same to the last bit, and prints a diagnosis
of the system: what a host sends with a report of a solve that went wrong.

The files have a JSON Schema (draft 2020-12), in [`schema/`](schema): a
document, a solve log, a request and an answer of `request`, each made from the
types that are written (`interchange::schema`, with the `schema` feature), every
family, entity and constraint kind a definition of its own and described in
words. A host in another language, or a model that writes sketches, checks what
it writes against it; what a schema cannot say (that a constraint's entity is
there and of its kind) reading the document checks.

### A benchmark, and a judge for it

The three corpora are a benchmark: 558 2D sketches, 180 3D sketches and 391
assemblies, each drawn off its solution and labelled (solves, can still move,
conflicts, repeats itself), written out as documents with

```sh
GCS_BENCHMARK=out cargo test --release --all-features \
    --test corpus --test space3d_corpus --test assembly_corpus export_benchmark -- --ignored
```

(about 16 MB; `out/<family>/<id>.json` and `out/<family>/manifest.json`).
`gcs-eval [--reference ref.json] <model.json>…` judges a model, whatever wrote
it: it solves a copy where it stands and says whether it converged, the
freedoms left, how many constraints repeat and how many conflict, whether it is
fully defined; and, against a reference, how like it a 2D sketch is by the names
they share, after the rigid motion that fits them best
(`interchange::evaluate`). For a model that writes sketches from words, that is
what its sketches are to be judged by.

### Models people made: `cargo xtask corpus`

Those corpora are made here. Public corpora of models people made in a CAD
system are fetched, checked against the sizes and SHA-256 sums (or the git
commit) pinned in `xtask/sources.toml`, converted into gcs documents and
measured by

```sh
cargo xtask corpus list               # the sources, their licences and terms
cargo xtask corpus fetch automate     # download and check (0.9 GB)
cargo xtask corpus update             # what upstream has now; pins change only by hand
cargo xtask corpus convert automate   # into gzipped JSON Lines, one case a line
cargo xtask corpus report automate    # as stored, the diagnosis, solved again, time
```

The data stays outside the repository (`GCS_CORPUS_DIR`, or `gcs-corpus` in
the user's cache folder). The sources so far are AutoMate's 255 211 Onshape
assemblies (CC0), four shards of SketchGraphs' Onshape sketches (Onshape's
terms: used here, not passed on), the FreeCAD parts library's 3 237
FreeCAD documents (CC-BY 3.0, 8 372 sketches) and SolveSpace's 256 test
models (GPL, used here, not passed on). A source for non-commercial
research only is fetched only with `--non-commercial-research`. `cargo xtask
corpus sample automate 40` writes a small sample of the CC0 assemblies into
`tests/real_assemblies/`, which `tests/real_assemblies.rs` holds gcs to, and
`cargo xtask corpus sample freecad-library 40` a sample of the FreeCAD
sketches, with who drew them, into `tests/real_sketches/`, which
`tests/real_sketches.rs` holds gcs to. Of the constraints in SketchGraphs'
sketches, gcs's vocabulary has 99.56%, and of FreeCAD's it converts 99.99%
(`benches/BASELINE.md`); `cargo xtask corpus show <source> <id>` writes out
the sketch a case was converted from.

## Development

```sh
cargo fmt --all -- --check
cargo clippy --all-targets --all-features -- -D warnings
cargo test --all-features     # about a minute; most of it is the assembly corpus
cargo bench                   # criterion benchmarks, see benches/BASELINE.md
GCS_PROPTEST_SEED=7 cargo test --all-features --test properties   # other random cases, 20× as many
cargo +nightly fuzz run request_sketch fuzz/corpus/request_sketch fuzz/seeds/request_sketch   # or request_space, request_assembly, read_document
```

## Status and roadmap

The API is usable but still moving; see [ROADMAP.md](ROADMAP.md) for the
planned improvements and [CHANGELOG.md](CHANGELOG.md) for what changed in
each release.
