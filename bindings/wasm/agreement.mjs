// The WebAssembly binding against a native build, to the last bit (C-39):
// each document of `agreement.json` (cases of the 2D corpus, solved by a
// native build with the default options; `write_wasm_agreement` in
// `tests/corpus.rs` writes it) read, solved and compared — what the solve
// says, its iterations and residual, and every parameter. Made as the module
// docs of `bindings/wasm/src/lib.rs` say, then
// `node bindings/wasm/agreement.mjs`.
import { readFileSync } from "node:fs";
import { createRequire } from "node:module";

const require = createRequire(import.meta.url);
const { Sketch } = require("./pkg/gcs_wasm.js");

const here = new URL(".", import.meta.url);
const agreement = JSON.parse(readFileSync(new URL("agreement.json", here), "utf8"));

// The same number, to the last bit (and NaN as NaN).
const same = (a, b) => Object.is(a, b);

let differ = [];
for (const c of agreement.cases) {
  const sk = Sketch.fromJson(c.document);
  const r = sk.solve();
  const params = sk.params();
  const what = [];
  if (r.status !== c.status) what.push(`status ${r.status} for ${c.status}`);
  if (r.iterations !== c.iterations) what.push(`${r.iterations} iterations for ${c.iterations}`);
  if (!same(r.residual, c.residual)) what.push(`residual ${r.residual} for ${c.residual}`);
  const first = params.findIndex((p, k) => !same(p, c.params[k]));
  if (params.length !== c.params.length) {
    what.push(`${params.length} parameters for ${c.params.length}`);
  } else if (first >= 0) {
    const off = params.reduce((m, p, k) => Math.max(m, Math.abs(p - c.params[k])), 0);
    what.push(`parameter ${first} ${params[first]} for ${c.params[first]}, the most off by ${off}`);
  }
  if (what.length > 0) differ.push(`${c.id}: ${what.join("; ")}`);
}
const agreed = agreement.cases.length - differ.length;
console.log(
  `gcs-wasm agreement: ${agreed} of ${agreement.cases.length} cases as a native build ` +
    `(${agreement.made_on}) solves them, to the last bit`,
);
for (const d of differ) console.log(`  ${d}`);
if (differ.length > 0) process.exit(1);
