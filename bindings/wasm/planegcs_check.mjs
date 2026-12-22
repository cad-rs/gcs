// planegcs's sketches on gcs, without planegcs: every case of
// planegcs_cases.json (written by tools/vs-planegcs/migration.mjs, which
// ran them on planegcs too) translated by planegcs.mjs and solved by this
// build of the binding. Each solves, nothing is left out, and gcs takes
// planegcs's answer as solved; where the two answered the same, gcs still
// does, and it counts the degrees of freedom planegcs counted.
//
//     node planegcs_check.mjs        (after the build, from bindings/wasm)

import { readFileSync } from "node:fs";
import { createRequire } from "node:module";
import { fileURLToPath } from "node:url";
import path from "node:path";

import { fromPlanegcs, applySolution } from "./planegcs.mjs";

const here = path.dirname(fileURLToPath(import.meta.url));
const require = createRequire(import.meta.url);
const { request } = require(path.join(here, "pkg/gcs_wasm.js"));
const { cases } = JSON.parse(readFileSync(path.join(here, "planegcs_cases.json"), "utf8"));

const TOLERANCE = 1e-7;
const FIELDS = ["x", "y", "radius", "radmin", "start_angle", "end_angle"];

function solve(primitives) {
  const { edits, skipped } = fromPlanegcs(primitives);
  const answer = JSON.parse(request(JSON.stringify({ format: "gcs", version: 1, request: "edit", edits: [...edits, { edit: "solve" }] })));
  if (answer.answer !== "edited") return { error: answer.message };
  const outcome = answer.results[answer.results.length - 1].outcome;
  const dof = JSON.parse(request(JSON.stringify({ format: "gcs", version: 1, request: "query", model: answer.model, queries: [{ query: "dof" }] }))).results[0];
  return { converged: outcome.converged, skipped, dof, solved: applySolution(primitives, answer.model) };
}

function apart(a, b) {
  const byId = new Map(b.map((p) => [p.id, p]));
  let most = 0;
  for (const p of a) {
    const q = byId.get(p.id);
    for (const f of FIELDS) {
      if (typeof p[f] !== "number" || typeof q?.[f] !== "number") continue;
      let d = Math.abs(p[f] - q[f]);
      if (f.endsWith("_angle") && p.type !== "arc_of_hyperbola" && p.type !== "arc_of_parabola") {
        d = Math.abs(d - 2 * Math.PI * Math.round(d / (2 * Math.PI)));
      }
      most = Math.max(most, d);
    }
  }
  return most;
}

const wrong = [];
for (const c of cases) {
  const g = solve(c.primitives);
  const said = (why) => wrong.push(`${c.name}: ${why}`);
  if (g.error) {
    said(g.error);
    continue;
  }
  if (!g.converged) said("does not solve");
  if (g.skipped.length) said(`leaves out ${g.skipped.map((s) => s.type).join(", ")}`);
  const pg = c.planegcs;
  if (!pg.solved) continue; // planegcs could not say (pg.says)
  const back = solve(pg.solved);
  if (!back.converged || apart(back.solved, pg.solved) > TOLERANCE) said("does not take planegcs's answer");
  if (c.verdict === "same" && apart(g.solved, pg.solved) > TOLERANCE) said("answers otherwise than planegcs");
  const spline = c.primitives.some((p) => p.type === "bspline");
  if (g.dof !== pg.dof - (spline ? 4 : 0)) said(`counts ${g.dof} degrees of freedom, planegcs ${pg.dof}`);
}
const compared = cases.filter((c) => c.planegcs.solved).length;
console.log(`gcs-wasm and planegcs's sketches: ${cases.length - wrong.length} of ${cases.length} as they were (${compared} against planegcs's answers)`);
for (const w of wrong) console.log(`  ${w}`);
process.exitCode = wrong.length ? 1 : 0;
