// The WebAssembly binding run in Node: a sketch built, solved, diagnosed and
// dragged through the typed `Sketch`, what does not fit it refused, and one
// solved and diagnosed through `request`. Made as the module docs of
// `bindings/wasm/src/lib.rs` say, then `node bindings/wasm/test.mjs`.
import assert from "node:assert/strict";
import { createRequire } from "node:module";

const require = createRequire(import.meta.url);
const { request, Sketch } = require("./pkg/gcs_wasm.js");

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
console.log("gcs-wasm: built, solved, diagnosed, dragged and refused as it should");
