// planegcs's own sketches, translated by bindings/wasm/planegcs.mjs, on gcs
// and on planegcs (tracking item C-41): does the table of
// docs/FROM_PLANEGCS.md say what planegcs means?
//
// A case is a small sketch in planegcs's JSON, of one kind of constraint (or
// geometry), drawn off what it asks. Each solver solves it from there; then
// each starts from the other's answer, which it should take as solved
// (nothing moves), and the two count the same degrees of freedom. Where the
// sketch is determined, the two answers are one.
//
// planegcs is LGPL: it is installed here by hand, not in the workspace or the
// package, and CI does not run this. From the repository root, with the wasm
// binding built for Node (bindings/wasm/pkg, see bindings/wasm/src/lib.rs):
//
//     npm install --prefix tools/vs-planegcs --ignore-scripts --no-save @salusoft89/planegcs@1.3.0
//     node tools/vs-planegcs/migration.mjs [--write bindings/wasm/planegcs_cases.json]
//
// `--write` keeps the cases and planegcs's answers, which
// bindings/wasm/planegcs_check.mjs then holds gcs to without planegcs.

import { writeFileSync } from "node:fs";
import { createRequire } from "node:module";
import { fileURLToPath } from "node:url";
import path from "node:path";

import { init_planegcs_module, GcsWrapper, SolveStatus, DebugMode } from "@salusoft89/planegcs";
import { cases } from "./migration_cases.mjs";
import { fromPlanegcs, applySolution } from "../../bindings/wasm/planegcs.mjs";

const here = path.dirname(fileURLToPath(import.meta.url));
const require = createRequire(import.meta.url);
const gcs = require(path.join(here, "../../bindings/wasm/pkg/gcs_wasm.js"));

let mod = await init_planegcs_module();

// planegcs's answer: its status, its degrees of freedom, the primitives as
// solved. A fault of its own (its wasm trapping) is an answer too, after
// which it is loaded again.
async function byPlanegcs(primitives) {
  try {
    return answerOfPlanegcs(primitives);
  } catch (e) {
    mod = await init_planegcs_module();
    return { status: `fault: ${String(e.message ?? e).split(/\r?\n/)[0]}`, ok: false };
  }
}
function answerOfPlanegcs(primitives) {
  const wrapper = new GcsWrapper(new mod.GcsSystem(), mod);
  wrapper.debug_mode = DebugMode.NoDebug;
  try {
    wrapper.push_primitives_and_params(structuredClone(primitives));
    const status = wrapper.solve();
    wrapper.apply_solution();
    const dof = wrapper.gcs.dof();
    const conflicting = wrapper.get_gcs_conflicting_constraints();
    const redundant = wrapper.get_gcs_redundant_constraints();
    const solved = structuredClone(wrapper.sketch_index.get_primitives());
    return { status: SolveStatus[status] ?? status, dof, conflicting, redundant, solved, ok: status === SolveStatus.Success || status === SolveStatus.Converged };
  } finally {
    wrapper.destroy_gcs_module();
  }
}

function ask(text) {
  return JSON.parse(gcs.request(JSON.stringify(text)));
}

// gcs's answer, the same.
function byGcs(primitives) {
  const { edits, skipped } = fromPlanegcs(primitives);
  const edited = ask({ format: "gcs", version: 1, request: "edit", edits: [...edits, { edit: "solve" }] });
  if (edited.answer !== "edited") return { error: edited.message ?? JSON.stringify(edited), skipped };
  const outcome = edited.results[edited.results.length - 1].outcome;
  const queried = ask({ format: "gcs", version: 1, request: "query", model: edited.model, queries: [{ query: "dof" }] });
  const dof = queried.results?.[0]?.dof ?? queried.results?.[0];
  return { status: outcome.status, ok: outcome.converged, dof, skipped, model: edited.model, solved: applySolution(primitives, edited.model) };
}

const FIELDS = ["x", "y", "radius", "radmin", "start_angle", "end_angle"];
const ANGLES = new Set(["start_angle", "end_angle"]);

// How far apart two sketches' geometry is, the most of any number.
function apart(a, b) {
  const byId = new Map(b.map((p) => [p.id, p]));
  let most = 0;
  for (const p of a) {
    const q = byId.get(p.id);
    if (!q) continue;
    for (const f of FIELDS) {
      if (typeof p[f] !== "number" || typeof q[f] !== "number") continue;
      let d = Math.abs(p[f] - q[f]);
      if (ANGLES.has(f) && p.type !== "arc_of_hyperbola" && p.type !== "arc_of_parabola") {
        d = Math.abs(Math.remainder(p[f] - q[f], 2 * Math.PI));
      }
      most = Math.max(most, d);
    }
  }
  return most;
}
Math.remainder ??= (x, y) => x - y * Math.round(x / y);

const TOLERANCE = 1e-7;
const rows = [];
const kept = [];
for (const c of cases) {
  const pg = await byPlanegcs(c.primitives);
  const g = byGcs(c.primitives);
  const row = { name: c.name, of: c.of, planegcs: pg.status, gcs: g.status ?? `error: ${g.error}`, dofs: `${pg.dof}/${g.dof}` };
  if (g.skipped?.length) row.skipped = g.skipped.map((s) => `${s.type}: ${s.why}`).join("; ");
  if (pg.ok && g.ok) {
    // Each from the other's answer.
    const gFromPg = byGcs(pg.solved);
    const pgFromG = await byPlanegcs(g.solved);
    row.gcsTakesPlanegcs = gFromPg.ok ? apart(gFromPg.solved, pg.solved) : `${gFromPg.status ?? gFromPg.error}`;
    row.planegcsTakesGcs = pgFromG.ok ? apart(pgFromG.solved, g.solved) : `${pgFromG.status}`;
    row.apart = apart(pg.solved, g.solved);
  }
  const taken = (v) => typeof v === "number" && v < TOLERANCE;
  if (c.meaning) {
    // planegcs cannot say: what FreeCAD means can.
    row.meaning = g.ok ? c.meaning(g.solved) : "unsolved";
    row.why = c.why;
    row.verdict = g.ok && !(g.skipped?.length) && taken(row.meaning) ? "means" : "DIFFERS";
  } else if (pg.ok && g.ok && !(g.skipped?.length) && taken(row.gcsTakesPlanegcs) && taken(row.planegcsTakesGcs)) {
    // Its B-spline has its ends as four numbers of their own, which nothing
    // ties to the poles: planegcs counts four more.
    const spline = c.primitives.some((p) => p.type === "bspline");
    row.verdict = pg.dof !== g.dof && !(spline && pg.dof === g.dof + 4) ? "dof" : row.apart < TOLERANCE ? "same" : "agree";
  } else row.verdict = "DIFFERS";
  rows.push(row);
  kept.push({
    name: c.name, of: c.of, verdict: row.verdict, primitives: c.primitives,
    planegcs: c.meaning ? { says: c.why } : { status: pg.status, dof: pg.dof, solved: pg.solved },
  });
}

const fmt = (v) => (typeof v === "number" ? v.toExponential(1) : String(v));
for (const r of rows) {
  console.log(
    [r.verdict.padEnd(7), r.name.padEnd(44), `pg ${r.planegcs}`.padEnd(14), `gcs ${r.gcs}`.padEnd(16), `dof ${r.dofs}`.padEnd(10),
      r.meaning === undefined ? `apart ${fmt(r.apart)}  g<-pg ${fmt(r.gcsTakesPlanegcs)}  pg<-g ${fmt(r.planegcsTakesGcs)}` : `meaning ${fmt(r.meaning)} (${r.why})`,
      r.skipped ? `skipped: ${r.skipped}` : ""].join("  "),
  );
}
const count = (v) => rows.filter((r) => r.verdict === v).length;
const types = new Set(cases.flatMap((c) => c.of));
console.log(`\n${rows.length} cases, ${types.size} kinds of planegcs: ${count("same")} the same answer, ${count("agree")} each taking the other's, ${count("dof")} so but counting other degrees of freedom, ${count("means")} as FreeCAD means where planegcs cannot say, ${count("DIFFERS")} differ`);

const at = process.argv.indexOf("--write");
if (at > 0) {
  const out = process.argv[at + 1];
  writeFileSync(out, JSON.stringify({ planegcs: "@salusoft89/planegcs 1.3.0", cases: kept }, null, 1) + "\n");
  console.log(`wrote ${out}`);
}
process.exitCode = count("DIFFERS") ? 1 : 0;
