// The WebAssembly binding run in Node: a sketch built, solved, diagnosed and
// dragged through the typed `Sketch`, what does not fit it refused, and one
// solved and diagnosed through `request`; a post built and dragged through
// `SpaceSketch`, a hinged arm driven and dragged through `Assembly` and its
// `Motion`, and every class taking one edit or query by name at a time. Made
// as the module docs of `bindings/wasm/src/lib.rs` say, then
// `node bindings/wasm/test.mjs`.
import assert from "node:assert/strict";
import { createRequire } from "node:module";

const require = createRequire(import.meta.url);
const { request, Sketch, SpaceSketch, Assembly } = require("./pkg/gcs_wasm.js");

// ── The typed sketch ────────────────────────────────────────────────────────

// A rectangle from four lines, its lower left corner held at the origin, its
// width 4: free to grow upward.
const sk = new Sketch();
const bottom = sk.addLine(0, 0, 4, 0);
const right = sk.addLine(4, 0, 4.2, 3);
const top = sk.addLine(4.2, 3, 0.1, 3.1);
const left = sk.addLine(0.1, 3.1, 0, 0);
for (const [a, b] of [[bottom, right], [right, top], [top, left], [left, bottom]]) {
  sk.addConstraint({ Coincident: [sk.lineEnd(a), sk.lineStart(b)] });
}
sk.addConstraint({ Horizontal: bottom });
sk.addConstraint({ Horizontal: top });
sk.addConstraint({ Vertical: right });
sk.addConstraint({ Vertical: left });
sk.addConstraint({ Fixed: { point: sk.lineStart(bottom), x: 0, y: 0 } });
const width = sk.addConstraint({ LineLength: { line: bottom, length: 4 } });
assert.equal(sk.constraintCount, 10);
assert.deepEqual(sk.lineEnd(right), { LineEnd: right });

const solved = sk.solve();
assert.equal(solved.converged, true, JSON.stringify(solved));
assert.equal(solved.status, "Converged");
assert.equal(sk.dof(), 1);
assert.equal(sk.diagnose().dof, 1);
assert.equal(sk.status().constraints.length, 10);
assert.equal(sk.entityKind(right), "Line");
// The top held takes its last freedom; let go, it is free again.
sk.fixEntity(top);
assert.equal(sk.dof(), 0);
sk.unfixEntity(top);
assert.equal(sk.dof(), 1);

// Dragged up by its upper right corner, a frame at a time, with a budget.
const corner = sk.lineEnd(right);
const drag = sk.beginDrag([corner], 30);
assert.deepEqual(drag.handles, [corner]);
let frame;
for (let step = 1; step <= 10; step++) {
  frame = sk.dragTo(drag, [4, 3 + 0.2 * step]);
}
assert.equal(frame.reached, true, JSON.stringify(frame));
assert.equal(sk.endDrag(drag).converged, true);
const [x, y] = sk.pointCoords(corner);
assert.ok(Math.abs(x - 4) < 1e-9 && Math.abs(y - 5) < 1e-6, `${x} ${y}`);

// A wider rectangle, solved with options of its own.
sk.setConstraintValue(width, 6);
assert.equal(sk.constraintValue(width), 6);
assert.equal(sk.solve({ tolerance: 1e-12 }).converged, true);
assert.ok(Math.abs(sk.measure(width) - 6) < 1e-9);
assert.equal(sk.wouldAdd({ LineLength: { line: top, length: 6 } }).verdict, "Redundant");

// What does not fit is thrown with what is wrong, and nothing changes.
const before = sk.params();
const refused = [
  [() => sk.addPoint(NaN, 0), /not a finite number/],
  [() => sk.lineStart(99), /there is no entity 99/],
  [() => sk.addConstraint({ Radius: { circle: right, radius: 1 } }), /refers to entity 1, a Line/],
  [() => sk.addConstraint({ NoSuchThing: 3 }), /a constraint: unknown variant/],
  [() => sk.setConstraintValue(0, 1), /has no value to set/],
  [() => sk.beginDrag([]), /a drag of no point/],
  [() => sk.dragTo(sk.beginDrag([corner]), [1, 2, 3, 4]), /2 cursors for 1 handles/],
  [() => Sketch.fromJson("{"), /EOF while parsing/],
];
for (const [call, said] of refused) {
  assert.throws(call, said);
}
assert.deepEqual(sk.params(), before);
assert.equal(sk.constraintCount, 10);
// And the sketch goes on as before.
assert.equal(sk.solve().converged, true);

// Written out and read back, it is the same sketch.
const again = Sketch.fromJson(sk.toJson());
assert.deepEqual(again.params(), sk.params());
assert.equal(again.dof(), 1);

// What was removed is taken out, and the rest numbered anew.
{
  const small = new Sketch();
  const gone = small.addPoint(5, 5);
  const line = small.addLine(0, 0, 1, 0);
  const flat = small.addConstraint({ Horizontal: line });
  small.setEntityName(line, "base");
  small.setConstraintName(flat, "flat");
  assert.throws(() => small.setEntityName(gone, "base"), /the name is taken/);
  small.removeEntity(gone);
  const n = small.compact();
  assert.deepEqual(n, { entities: [null, 0], constraints: [0] });
  assert.equal(small.entityCount, 1);
  assert.deepEqual(small.constraint(0), { Horizontal: 0 });
  // The names are kept, under the new numbers.
  assert.equal(small.entityNamed("base"), 0);
  assert.equal(small.entityName(0), "base");
  assert.equal(small.constraintNamed("flat"), 0);
  assert.equal(small.constraintName(0), "flat");
  assert.equal(small.entityNamed("gone"), undefined);
  assert.equal(Sketch.fromJson(small.toJson()).entityNamed("base"), 0);
}

// Pieces of an ellipse, a hyperbola and a parabola; the parabola's focus held
// where its vertex is four below a point on it at x = 4.
{
  const conics = new Sketch();
  const arc = conics.addEllipseArc(0, 0, 3, 0, 2, 0, 1);
  const h = conics.addHyperbolaArc(0, 0, 3, 0, 4, -1, 1);
  const p = conics.addParabolaArc(0, 0, 0.2, 1.3, -2, 2);
  assert.deepEqual([arc, h, p].map((e) => conics.entityKind(e)), ["EllipseArc", "HyperbolaArc", "ParabolaArc"]);
  const [hx, hy] = conics.pointCoords({ Focus: h });
  assert.ok(Math.abs(hx - 5) < 1e-12 && Math.abs(hy) < 1e-12, `${hx} ${hy}`);
  conics.addConstraint({ Fixed: { point: { Vertex: p }, x: 0, y: 0 } });
  conics.addConstraint({ VerticalPoints: [{ Vertex: p }, { Focus: p }] });
  const on = conics.addContact(p, 4, 4);
  conics.addConstraint({ Fixed: { point: { OnCurve: on }, x: 4, y: 4 } });
  assert.equal(conics.solve().converged, true);
  const [fx, fy] = conics.pointCoords({ Focus: p });
  assert.ok(Math.abs(fx) < 1e-9 && Math.abs(fy - 1) < 1e-9, `${fx} ${fy}`);
  assert.throws(() => conics.addParabolaArc(0, 0, 1, NaN, 0, 1));
}

// ── Requests ────────────────────────────────────────────────────────────────

// Two points, the first held, five apart: the sketch as the crate writes it.
const sketch = {
  params: [0.0, 0.0, 3.0, 1.0],
  fixed: [false, false, false, false],
  entities: [
    { kind: "Point", param_start: 0, on: null, spline: null },
    { kind: "Point", param_start: 2, on: null, spline: null },
  ],
  constraints: [
    { Fixed: { point: { Point: 0 }, x: 0.0, y: 0.0 } },
    { PointDistance: { p1: { Point: 0 }, p2: { Point: 1 }, distance: 5.0 } },
  ],
};
const ask = (body) => JSON.parse(request(JSON.stringify({ format: "gcs", version: 1, ...body })));

const answered = ask({
  request: "solve",
  model: { family: "sketch", sketch },
  call: { call: "solve", options: { tolerance: 1e-10, max_iterations: 100, on_failure: "Restore" } },
});
assert.equal(answered.answer, "solved", JSON.stringify(answered));
assert.equal(answered.outcome.converged, true);
const [, , px, py] = answered.model.sketch.params;
assert.ok(Math.abs(Math.hypot(px, py) - 5) < 1e-9);

const diagnosed = ask({ request: "diagnose", model: answered.model });
assert.equal(diagnosed.answer, "diagnosed");
assert.equal(diagnosed.diagnosis.dof, 1);

assert.equal(JSON.parse(request("{")).answer, "error");

// Edited and asked about by name.
const built = ask({
  request: "edit",
  edits: [
    { edit: "add_point", name: "p", x: 0, y: 0 },
    { edit: "add_point", name: "q", x: 3, y: 1 },
    { edit: "fix", entity: "p" },
    { edit: "constrain", name: "d", constraint: { PointDistance: { p1: { Point: "p" }, p2: { Point: "q" }, distance: 5 } } },
    { edit: "solve" },
  ],
});
assert.equal(built.answer, "edited");
assert.deepEqual(built.results[3], { constraint: "d" });
const queried = ask({ request: "query", model: built.model, queries: [{ query: "conflicts" }, { query: "dof" }] });
assert.deepEqual(queried.results, [[], 1]);
const unnamed = ask({ request: "edit", edits: [{ edit: "fix", entity: "nowhere" }] });
assert.deepEqual([unnamed.answer, unnamed.at], ["error", 0]);

// A solve given a time keeps it by JavaScript's clock (the standard library
// has none here): with time enough it is solved, with none it stops.
const timed = (seconds) =>
  ask({
    request: "edit",
    model: built.model,
    edits: [
      { edit: "set_value", constraint: "d", value: 7 },
      { edit: "solve", seconds },
    ],
  });
const inTime = timed(60);
assert.equal(inTime.answer, "edited", JSON.stringify(inTime));
assert.equal(inTime.results[1].outcome.status, "Converged", JSON.stringify(inTime));
const outOfTime = timed(0);
assert.equal(outOfTime.answer, "edited", JSON.stringify(outOfTime));
assert.equal(outOfTime.results[1].outcome.status, "Interrupted", JSON.stringify(outOfTime));
// ── The typed 3D sketch ─────────────────────────────────────────────────────

// A post of height 5 standing upright on a held floor at a held spot.
const space = new SpaceSketch();
const floor = space.addPlane([0, 0, 0], [0, 0, 1]);
space.fixEntity(floor);
const spot = space.addPoint([1, 2, 0]);
space.fixEntity(spot);
const post = space.addLine([1.1, 2.2, 0.3], [1.5, 1.8, 4]);
space.addConstraint({ Coincident: [{ LineStart: post }, { Point: spot }] });
space.addConstraint({ LinePerpendicularPlane: { line: post, plane: floor } });
const height = space.addConstraint({ LineLength: { line: post, length: 5 } });
assert.equal(space.solve().converged, true);
assert.equal(space.dof(), 0);
assert.equal(space.entityKind(post), "SpaceLine");
const near = (a, b, tol) => a.every((v, i) => Math.abs(v - b[i]) < tol);
assert.ok(near(space.pointCoords({ LineEnd: post }), [1, 2, 5], 1e-9));
// Its height let go, its top dragged up: it stays upright on its spot.
space.removeConstraint(height);
const spaceDrag = space.beginDrag([{ LineEnd: post }], 30);
assert.deepEqual(spaceDrag.handles, [{ LineEnd: post }]);
for (let k = 1; k <= 10; k++) space.dragTo(spaceDrag, [[1.5, 2, 5 + 0.2 * k]]);
assert.equal(space.endDrag(spaceDrag).converged, true);
assert.ok(near(space.pointCoords({ LineEnd: post }), [1, 2, 7], 1e-6));
// A workplane, its sketch edited by name, its point read in space.
const w = space.addWorkplane([0, 0, 2], [0, 0, 1], [1, 0, 0]);
const madeOn = space.edit({ edit: "workplane", workplane: w, edits: [
  { edit: "add_point", name: "c", x: 1, y: 3 }] });
assert.deepEqual(madeOn.results[0], { entity: "c" });
assert.deepEqual(space.pointCoords({ OnWorkplane: { workplane: w, point: { Point: 0 } } }), [1, 3, 2]);
assert.deepEqual(space.workplaneAt(w), { origin: [0, 0, 2], axes: [[1, 0, 0], [0, 1, 0]], frame: null, name: null });
space.setWorkplaneName(w, "deck");
assert.deepEqual([space.workplaneNamed("deck"), space.workplaneName(w)], [w, "deck"]);
assert.equal(space.workplaneSketch(w).entityNamed("c"), 0);
const spaceBefore = space.toJson();
for (const [call, said] of [
  [() => space.addPoint([0, 0]), "three numbers"],
  [() => space.addPlane([0, 0, 0], [0, 0, 0]), "along no direction"],
  [() => space.addConstraint({ LineLength: { line: floor, length: 1 } }), "Plane"],
]) {
  assert.throws(call, new RegExp(said));
}
assert.throws(() => space.edit({ edit: "workplane", workplane: w, edits: [
  { edit: "add_point", name: "c", x: 0, y: 0 }] }), /taken/);
assert.equal(space.toJson(), spaceBefore);
assert.equal(SpaceSketch.fromJson(space.toJson()).toJson(), spaceBefore);

// ── The typed assembly ──────────────────────────────────────────────────────

// A base held where it is and an arm hinged to it, its motor at half a radian.
const asm = new Assembly();
const base = asm.addBody();
const arm = asm.addBody([0.1, -0.2, 0.05], [0.02, 0, 0.1, 1]);
asm.ground(base);
const plain = { origin: [0, 0, 0], rotation: [0, 0, 0, 1] };
const joint = asm.addConstraint({ Joint: { body1: base, frame1: plain, body2: arm, frame2: plain, joint: "Revolute" } });
const motor = asm.addConstraint({ Drive: { joint, coordinate: "Angle", value: 0.5 } });
assert.equal(asm.solve().converged, true);
assert.equal(asm.dof(), 0);
// The arm's own x axis, turned by its quaternion.
const xAxis = () => {
  const [x, y, z, w4] = asm.pose(arm).rotation;
  return [1 - 2 * (y * y + z * z), 2 * (x * y + w4 * z), 2 * (x * z - w4 * y)];
};
const along = (a) => [Math.cos(a), Math.sin(a), 0];
assert.ok(near(xAxis(), along(0.5), 1e-9));
let motion = asm.beginMotion();
const quarter = 0.5 + Math.PI / 2;
const driven = asm.driveTo(motion, [[motor, quarter]]);
assert.equal(driven.reached, true, JSON.stringify(driven));
assert.ok(near(xAxis(), along(quarter), 1e-9));
assert.ok(Math.abs(asm.constraintValue(motor) - quarter) < 1e-9);
// The motor off, the motion is of the assembly as it was.
asm.setConstraintEnabled(motor, false);
assert.throws(() => asm.dragTo(motion, [[arm, [2, 0, 0]]], [[0, 2, 0]]), /begin another/);
motion = asm.beginMotion();
for (let k = 1; k <= 12; k++) {
  const a = quarter + (k * Math.PI) / 2 / 12;
  const frame = asm.dragTo(motion, [[arm, [2, 0, 0]]], [[2 * Math.cos(a), 2 * Math.sin(a), 0]]);
  assert.equal(frame.reached, true, JSON.stringify(frame));
}
assert.ok(near(xAxis(), along(quarter + Math.PI / 2), 1e-6));
asm.setBodyName(arm, "arm");
assert.ok(asm.query({ query: "describe" }).bodies.some((b) => b.body === "arm"));
assert.equal(asm.query({ query: "dof" }), asm.dof());
const asmBefore = asm.toJson();
for (const [call, said] of [
  [() => asm.addBody(undefined, [0, 0, 0, 0]), /no length/],
  [() => asm.place(9, [0, 0, 0]), /there is no body 9/],
  [() => asm.setConstraintValue(0, 1), /has no value to set/],
  [() => asm.edit({ edit: "add_body", name: "arm" }), /taken/],
  [() => asm.driveTo(asm.beginMotion(), [[0, 1]]), /no enforced constraint/],
]) {
  assert.throws(call, said);
}
assert.equal(asm.toJson(), asmBefore);
assert.equal(Assembly.fromJson(asmBefore).toJson(), asmBefore);

// ── What the 2D calls do not have, by name ──────────────────────────────────

const curves = new Sketch();
const spline = curves.edit({ edit: "add_spline_through", name: "s", degree: 3,
  points: [[0, 0], [1, 2], [3, 1], [4, 3]] });
assert.equal(spline.entity, "s");
const count = curves.entityCount;
assert.throws(() => curves.edit({ edit: "add_point", name: "s", x: 0, y: 0 }), /taken/);
assert.equal(curves.entityCount, count);
assert.equal(curves.query({ query: "dof" }), curves.dof());

console.log("gcs-wasm: built, solved, diagnosed, dragged and refused as it should, in 2D, in 3D and assembled");
