// The WebAssembly binding run in Node: a sketch solved and diagnosed through
// it. Made as the module docs of `bindings/wasm/src/lib.rs` say, then
// `node bindings/wasm/test.mjs`.
import assert from "node:assert/strict";
import { createRequire } from "node:module";

const require = createRequire(import.meta.url);
const { request } = require("./pkg/gcs_wasm.js");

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

const solved = ask({
  request: "solve",
  model: { family: "sketch", sketch },
  call: { call: "solve", options: { tolerance: 1e-10, max_iterations: 100, on_failure: "Restore" } },
});
assert.equal(solved.answer, "solved", JSON.stringify(solved));
assert.equal(solved.outcome.converged, true);
const [, , x, y] = solved.model.sketch.params;
assert.ok(Math.abs(Math.hypot(x, y) - 5) < 1e-9);

const diagnosed = ask({ request: "diagnose", model: solved.model });
assert.equal(diagnosed.answer, "diagnosed");
assert.equal(diagnosed.diagnosis.dof, 1);

assert.equal(JSON.parse(request("{")).answer, "error");
console.log("gcs-wasm: solved, diagnosed and refused as it should");
