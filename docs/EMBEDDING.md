# Embedding gcs in an editor

How a host (a CAD program, a web sketcher, a tool an agent drives) keeps a
sketch in gcs while a user edits it: what to keep on each side, what to call
after each action, what to show, and how drags, undo, deletions and saving fit
in. [`examples/editor.rs`](../examples/editor.rs) is the loop below as a
program (`cargo run --example editor`; `cargo test` runs it and checks what it
prints). The 3D sketch (`SpaceSketch`) and the assembly (`ConstraintSystem`)
are kept the same way; their calls are named alike.

Coming from planegcs (FreeCAD's solver, or its npm build)?
[FROM_PLANEGCS.md](FROM_PLANEGCS.md) maps its primitives and constraints to
gcs, with a translator for its JSON.

## 1. Pick the surface

| Host | Use | Notes |
|---|---|---|
| Rust, in process | `gcs::Sketch` | Everything below; `&mut` calls, no I/O, no threads of its own |
| JavaScript / TypeScript | `bindings/wasm`: the classes `Sketch`, `SpaceSketch` and `Assembly`, and `request` | A class holds a model between calls (drag, or drive, frame by frame) and takes one edit or query of a request at a time for what it has no call for; `request` is stateless JSON |
| Python | `bindings/python`: `gcs.Sketch`, `gcs.SpaceSketch`, `gcs.Assembly`, `gcs.request` | As the wasm binding |
| C, C++, anything with a C FFI | `bindings/c`: `gcs_request` | JSON in, JSON out, one call per request; check `gcs_version()` against `GCS_VERSION` |
| An agent, or a host that writes models | `gcs_host::request`, the MCP server | Edits and queries by name, made whole or not at all |

A stateless request carries the whole model in and out. That is the right
shape for an agent, a server or a batch job; for an interactive editor that
drags, hold a `Sketch` (Rust, or the typed class of a binding) and call it.

## 2. What each side keeps

The host keeps its document: features, history, styling, its own element ids.
gcs keeps the sketch's geometry and constraints, numbered:

- **Entities** have ids (`usize`) and **constraints** indices. Both stay put
  for the life of the sketch: a removed one leaves its slot empty, so ids the
  host holds never shift under it. `compact` (section 8) is the one call that
  renumbers.
- **Names** carry the host's ids. Name every entity and constraint by the
  host's id (`set_entity_name`, `set_constraint_name`), and every report can
  be read back in them: `names().entity(id)`, `names().constraint(index)`,
  and the other way `entity_named`, `constraint_named`. Names survive every
  edit and `compact`, are written and read with the sketch, and are what
  requests call things by.
- **Points** are not entities of their own unless the host draws a point: a
  line's ends are `PointRef::LineStart(line)` and `LineEnd(line)`, an arc's
  `Center`, `ArcStart`, `ArcEnd`. Two lines meet by `Coincident`.

## 3. After each action: solve, then show

An edit (an entity drawn, a constraint added, a dimension changed) is followed
by a `solve`, which moves the sketch as little as it can from where it stands.
Its `SolveResult` says how it went:

| `status` | Show |
|---|---|
| `Converged`, `ConvergedToPrecision`, `ConvergedRedundant` | the new geometry (the last two: met as nearly as the numbers, or redundant constraints that disagree by a hair, allow) |
| `BranchFlip` | the geometry, and that a tangency or an angle came out on its other side, or a drag stopped short of turning something inside out; `flip(constraint)` puts one back, `restore_sides(&sides)` all of them (`sides()` taken before) |
| `Stalled`, `MaxIterations`, `Singular`, `Diverged` | the geometry as left, or put back (`SolveOptions::on_failure`), and the diagnosis below |
| `Interrupted` | what it had not finished put back: it ran out of time (section 10) |

Then `status()` (after a solve, not every frame: it factorises) gives the
state to colour by: one `EntityStatus` per entity (`WellDefined`,
`UnderDefined`, `OverDefined`, `Singular`, conflicting or unsolved) and one
`ConstraintStatus` per constraint (`Met`, `Unmet`, `Redundant`,
`PartiallyRedundant`, `Conflicting`, `Singular`, `Inactive`), with `dof`, the
degrees of freedom left. `freedoms()` says how each entity can still move
(slide, turn about a point, grow), for arrows on the canvas.

A constraint the user asked for is added with `try_add_constraint`, which
refuses one that refers to what is not there or has a value that is not
finite, and says why; `add_constraint` panics on it, as indexing past a slice
does. `would_add(c)` says, before adding, whether `c` would be redundant or
conflict, and how many freedoms it would take: for greying out a tool.

## 4. When it cannot be met

A conflict is a set of constraints that cannot all hold while any one of them
could go. `conflicts()` lists the sets, each newest constraint first: taking
out the first of every set lets the sketch solve. `advise()` turns
every problem (a conflict, a redundancy, what is still under-defined) into
fixes, each an edit: set a dimension to the value the rest make it, take a
constraint out, add a dimension where something is free. Read through the
names, they are what a user can act on:

```text
conflicting: ["diagonal", "width"]
fix: set diagonal from 7 to 6
fix: take out diagonal
fix: set width from 6 to 7
```

A redundant constraint is no conflict: the sketch solves, and the status says
which constraints say the same thing. `diagnose()` has the numbers behind the
status (rank, dependency groups) for a host that wants them.

## 5. Dimensions

`set_constraint_value(index, value)` and a solve: a value far from where the
geometry is is walked to a step at a time, so the sketch keeps its shape on
the way (and says `BranchFlip` if it had to leave it). A dimension can also be
given a range instead of a value (`set_constraint_limits`), a priority
(`set_constraint_priority`: what gives first when not all can hold), or an
expression over variables (`add_variable`, `set_constraint_expression`).
`measure_constraint(c)` is what a constraint would measure, without adding it:
for showing a dimension before it is placed.

## 6. Drags

On mouse-down, `begin_drag(&[points])` takes the points held under the cursor
(handles); on each mouse move, `drag_to(&drag, &[cursor])` moves them as near
the cursor as the constraints let them and returns a `DragFrame`: whether it
`reached` the cursor, how far off it stayed (`tracking_error`), the status. On
mouse-up, `end_drag(drag)` settles it with a full solve. A frame is solved
from the last one, so a drag follows the geometry continuously rather than
jumping between solutions; `drag_to_with` gives a frame `SolveOptions` (an
iteration limit, a `Stop` for a time budget) for a large sketch. One drag runs
at a time: `begin_drag` again (or `compact`) ends it, and a frame asked with
its old token moves nothing and says `Stalled`. An arc's end is derived, not a
handle: drag a point coincident with it.

## 7. Undo

Two kinds of step, two kinds of snapshot:

- **Geometry only** (a drag, a solve): `params_snapshot()` before, and
  `set_params(snapshot)` to undo. Cheap: one `Vec<f64>`.
- **Structure** (an entity or a constraint added or removed, a value set):
  the sketch is `Clone`; keep a clone, or its JSON (`interchange`, below), and
  put it back. `topology_revision()` changes with every structural edit, so a
  host can tell whether a cached view of the structure is still good.

The typed bindings have no `set_params`: `toJson()` before, and
`Sketch.fromJson(saved)` (or `SpaceSketch.fromJson`, `Assembly.fromJson`) to
undo.

## 8. Deleting, and compacting

`remove_entity(id)` removes the entity and every constraint on it, and returns
those constraints' indices (to take them out of the host's lists too);
`remove_constraint(index)` removes one. Their slots stay empty, so nothing
else is renumbered.

Over a long session the empty slots add up. At a moment the host can renumber
what it keeps (a save, a close of the sketch), `compact()` takes them out and
returns a `Renumbering`: the new id of every old entity and constraint
(`None` for what is gone). Renumber the host's maps with it; names move with
their entities and need nothing. A drag in progress ends.

## 9. Saving

With the `serde` feature, `gcs::interchange` writes a sketch (and a 3D
sketch, an assembly) as versioned JSON, names, priorities, limits and all,
and reads it back the same to the bit; `schema/` has its JSON Schema. A
document can be solved again on any platform with the same result: gcs solves
to the last bit alike everywhere, WebAssembly included.

## 10. Time and threads

A `Sketch` is `Send`: solve it on a worker thread and hand the result back.
A solve or a drag frame can be given a `Stop` in its `SolveOptions`
(`Stop::after(duration)`, or `Stop::new()` and `stop()` from another thread),
past which it ends `Interrupted` and puts back what it had not finished; any
other call can be run under one (`Stop::during`), and a request takes
`"seconds"`. The independent pieces of a sketch are solved one by one and,
with the `rayon` feature, at once, to the same bits.

## 11. Through requests

A host that speaks JSON does all of the above with `request`: the edits
`add_line`, `constrain`, `set_value`, `remove_entity`, `drag`, `compact`,
`solve`, … and the queries `status`, `conflicts`, `advise`, `freedoms`, …,
with the host's ids as the names throughout (an edit's `name`, and any text
in a constraint). A request holds no session: the model goes in and comes out
whole, its edits made all or none, and a drag is one edit with every frame of
it. The README's "Other languages" lists the edits and queries; the schema
(`gcs_host::schema`, under the `schema` feature) has them all.
