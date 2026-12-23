# Benchmark baseline

Numbers from `cargo bench` (`benches/solve.rs`, criterion, 10 samples each,
median reported). They are a reference for spotting regressions on the same
machine, not a portable claim: re-measure before comparing.

- Machine: Windows 11 Pro, x86_64, `rustc 1.99.1`, bench profile (optimised).
- Date: 2026-11-13.
- "0.1.0" is commit `8094753`; "P0" is that commit plus the baseline fixes
  recorded under *Unreleased* in the changelog. The 0.1.0 column was measured
  by running this same bench file against that commit.

## 2D sketch

Fixtures are rectangles of 18 parameters and 18 equations each. The size in
the benchmark name is the number of parameters.

| Benchmark | What it measures | 0.1.0 | P0 | Speed-up |
|---|---|---:|---:|---:|
| `sketch/solve_chain/54` | cold solve, one connected component | 1.60 ms | 0.364 ms | 4.4× |
| `sketch/solve_chain/198` | | 68.9 ms | 7.54 ms | 9.1× |
| `sketch/solve_chain/792` | | 4.35 s | 357 ms | 12× |
| `sketch/resolve_chain/54` | warm re-solve, 1e-4 off the solution | 1.57 ms | 0.372 ms | 4.2× |
| `sketch/resolve_chain/198` | | 68.2 ms | 7.16 ms | 9.5× |
| `sketch/resolve_chain/792` | | 4.31 s | 362 ms | 12× |
| `sketch/solve_field/360` | cold solve, 20 independent rectangles | 2.11 ms | 1.27 ms | 1.7× |
| `sketch/solve_field/3600` | cold solve, 200 independent rectangles | 13.7 ms | 8.66 ms | 1.6× |
| `sketch/diagnose_chain/54` | rank-revealing diagnosis, one component | 220 µs | 226 µs | — |
| `sketch/diagnose_chain/198` | | 8.31 ms | 8.20 ms | — |
| `sketch/diagnose_chain/792` | | 737 ms | 767 ms | — |

## 3D geometric

A braced truss of points tied together by distances, one connected
component. The size in the benchmark name is the number of parameters. Each
point carries one redundant brace, so the diagnosis has dependencies to
resolve (75 redundant rows at 240 parameters, 255 at 780).

This fixture was added after the 0.1.0 comparison run, so the solve has no
0.1.0 number. The diagnosis "before" column is the same tree without the
change described below, which is the 0.1.0 code path for that function.

| Benchmark | What it measures | before | P0 | Speed-up |
|---|---|---:|---:|---:|
| `space/solve_truss/60` | cold solve, one connected component | — | 321 µs | — |
| `space/solve_truss/240` | | — | 14.3 ms | — |
| `space/solve_truss/780` | | — | 396 ms | — |
| `space/diagnose_truss/60` | diagnosis with redundant rows | 1.38 ms | 435 µs | 3.2× |
| `space/diagnose_truss/240` | | 779 ms | 35.4 ms | 22× |
| `space/diagnose_truss/780` | | about 113 s (criterion's estimate, not run to the end) | 2.43 s | about 47× |

The diagnosis speed-up is one change: the Gram matrix of the independent
rows used to be rebuilt and eliminated afresh for every dependent row; it is
now built and factored once and solved per row.

## Assembly (rigid pose)

A grounded body plus N rigid bodies in one connected cluster. The size in
the benchmark name is N.

| Benchmark | What it measures | 0.1.0 | P0 | Speed-up |
|---|---|---:|---:|---:|
| `assembly/solve_chain/5` | cold solve, each body mated to the previous | 287 µs | 66 µs | 4.3× |
| `assembly/solve_chain/20` | | 7.05 ms | 0.817 ms | 8.6× |
| `assembly/solve_chain/40` | | 47.6 ms | 4.22 ms | 11× |
| `assembly/solve_star/5` | cold solve, each body pinned to the ground | 316 µs | 75 µs | 4.2× |
| `assembly/solve_star/20` | | 8.58 ms | 0.884 ms | 9.7× |
| `assembly/solve_star/40` | | 61.1 ms | 4.28 ms | 14× |
| `assembly/diagnose_star/5` | rank-revealing diagnosis | 275 µs | 131 µs | 2.1× |
| `assembly/diagnose_star/20` | | 7.36 ms | 4.06 ms | 1.8× |
| `assembly/diagnose_star/40` | | 53.4 ms | 31.8 ms | 1.7× |

### After the move to the shared pipeline (P1.1)

The rigid-pose family now solves and diagnoses through the same pipeline as
the other two, and a body pinned in full by a `Fixed` constraint is
grounded (placed, not solved for). Same machine, same fixtures:

| Benchmark | P0 | P1.1 | Change |
|---|---:|---:|---:|
| `assembly/solve_chain/5` | 66 µs | 109 µs | 1.65× slower |
| `assembly/solve_chain/20` | 0.817 ms | 1.01 ms | 1.24× slower |
| `assembly/solve_chain/40` | 4.22 ms | 4.41 ms | level |
| `assembly/solve_star/5` | 75 µs | 88.5 µs | 1.18× slower |
| `assembly/solve_star/20` | 0.884 ms | 0.348 ms | 2.5× faster |
| `assembly/solve_star/40` | 4.28 ms | 0.695 ms | 6.2× faster |
| `assembly/diagnose_star/5` | 131 µs | 307 µs | 2.3× slower |
| `assembly/diagnose_star/20` | 4.06 ms | 6.50 ms | 1.6× slower |
| `assembly/diagnose_star/40` | 31.8 ms | 44.9 ms | 1.4× slower |

- The star is faster because its parts hang off the ground and now solve as
  independent six-column systems; it scales linearly in the number of parts.
- The chain is one coupled cluster either way, so only the fixed cost of
  the generic pipeline shows: noticeable at 5 bodies, gone by 40.
- The diagnosis pays that fixed cost too, and now also extracts dependency
  groups, which the assembly diagnosis did not report before.
- The 2D and 3D-geometric benchmarks moved by less than 15%, mostly down:
  the Newton loop no longer re-evaluates the residuals of a step it has
  just accepted.

Re-measured at the end of P1 (typed constraints, two-row `Parallel` and
four-row `Concentric`, restore on failure, the editing state): every
assembly benchmark is within 10% of the P1.1 column, in both directions.
That is no finding either way: these fixtures use coincident and angle
mates only, so the row change does not reach them, and a successful solve
never takes the restore path. A single run of `assembly/solve_chain/5`
read 125 µs; three repeats of it alone read 104 µs each, which is the
scatter to expect from one pass at 10 samples.

### After the step control became a trust region (P2.3)

Same machine. The dogleg takes the same steps as the old line search
wherever the full Gauss–Newton step is accepted, so the cost per iteration
is what matters here, not the iteration count.

| Benchmark | before | dogleg |
|---|---:|---:|
| `sketch/solve_chain/54` | 0.364 ms | 0.320 ms |
| `sketch/solve_chain/198` | 7.54 ms | 6.24 ms |
| `sketch/solve_chain/792` | 357 ms | 335 ms |
| `sketch/solve_field/3600` | 8.66 ms | 7.66 ms |
| `space/solve_truss/240` | 14.3 ms | 12.3 ms |
| `space/solve_truss/780` | 396 ms | 352 ms |
| `assembly/solve_chain/5` | 104 µs | 99.7 µs |
| `assembly/solve_chain/20` | 0.917 ms | 0.910 ms |
| `assembly/solve_chain/40` | 4.33 ms | 4.19 ms |
| `assembly/solve_star/40` | 0.692 ms | 0.677 ms |

The "before" column for the sketch and space rows is the P0 column above,
measured earlier, so the few percent in the dogleg's favour there are
within what separates two sessions; the assembly rows were measured the
same day. The reading is "level", not "faster".

A first version of the dogleg multiplied by the dense Jacobian three times
per iteration and made the 5-body chain 30% slower (132 µs). The products
now run over the non-zero entries of each row.

### After equations were weighed by their precision (P2.4)

Same machine. Near the origin every weight is one and the solve takes the
steps it took before, so this only asks what the bookkeeping costs. Two
mid-size cold solves, the previous commit and this one run alternately,
four rounds each (criterion medians, 6 s of measurement per run):

| Benchmark | before, four runs | mean | after, four runs | mean |
|---|---|---:|---|---:|
| `assembly/solve_chain/40` | 4.35 / 4.33 / 4.21 / 4.42 ms | 4.33 ms | 4.49 / 4.51 / 4.31 / 4.46 ms | 4.44 ms |
| `sketch/solve_chain/198` | 6.72 / 6.46 / 6.43 / 6.75 ms | 6.59 ms | 6.74 / 6.56 / 6.91 / 6.93 ms | 6.79 ms |

About 3% slower, against a spread of about 5% between runs of one build:
visible in the means, not in any single pair of runs. The small fixtures
are level. The cause was not found. It is not the weighting: both builds
do the same number of eliminations, normal-equation builds and residual
evaluations on these fixtures (6 / 6 / 8 for the sketch, 2 / 2 / 5 for the
assembly), and the difference stays when the weighting is switched off.
What is left is how the rewritten loop compiles. (Forcing the elimination
kernel inline made the solve 3.5× slower, so its code generation is
sensitive to the surroundings.) Worth a look when the factorisation is
replaced in P2.1 / P2.2, not before.

### After a small 2D component was held to its own size (P2.4)

Same machine. The fixtures are 4 × 3 rectangles, so every component is
larger than one unit and keeps the absolute tolerance; what is new on
them is the box around each component's entities, taken once per solve.
The `sketch/` group, the previous commit and this one run alternately,
three rounds each (criterion medians, 6 s of measurement per run):

| Benchmark | before, mean | after, mean | change |
|---|---:|---:|---:|
| `sketch/solve_chain/54` | 0.363 ms | 0.383 ms | +5.4% |
| `sketch/solve_chain/198` | 7.07 ms | 7.16 ms | +1.3% |
| `sketch/solve_chain/792` | 379 ms | 395 ms | +4.1% |
| `sketch/resolve_chain/54` | 0.362 ms | 0.385 ms | +6.5% |
| `sketch/resolve_chain/198` | 7.55 ms | 7.23 ms | −4.2% |
| `sketch/resolve_chain/792` | 388 ms | 390 ms | +0.6% |
| `sketch/solve_field/360` | 1.36 ms | 1.33 ms | −2.2% |
| `sketch/solve_field/3600` | 8.97 ms | 9.19 ms | +2.4% |
| `sketch/diagnose_chain/198` (code unchanged) | 9.17 ms | 9.01 ms | −1.8% |

No difference is resolved. The machine drifted during this run: one
build's own rounds differ by 10–20% (`solve_chain/54` before:
0.343 / 0.357 / 0.390 ms; `solve_chain/792` before: 349 / 370 / 420 ms),
the first round being the fastest for both builds; within that round the
pairs are within 3% either way (`solve_chain/54` 0.343 → 0.348 ms,
`solve_chain/792` 349 → 337 ms). The diagnosis, whose code did not change,
scatters by the same couple of percent.

### After the stored LU factorisation was made as fast as the elimination (P2.2)

Same machine. `LuFactors` (used by the diagnosis for its Gram system) did
the arithmetic of `gaussian_elimination` in two to three times the time.
Measured on dense symmetric positive definite matrices, one factorisation
and solve, release build:

| Unknowns | elimination | `LuFactors` before | `LuFactors` after |
|---:|---:|---:|---:|
| 54 | 0.029 ms | 0.056 ms | 0.026 ms |
| 198 | 0.60 ms | 2.00 ms | 0.74 ms |
| 240 | 1.15 ms | 3.54 ms | 1.23 ms |
| 780 | 41.1 ms | 112.8 ms | 44.0 ms |

(The “after” column is the slice-based loop with the factors still in a
vector per column; keeping them in the triangle removed those
allocations too.) The diagnosis benchmarks, the previous commit and this
one alternately, three rounds each (criterion medians):

| Benchmark | before | after | change |
|---|---:|---:|---:|
| `assembly/diagnose_star/5` | 0.314 ms | 0.319 ms | +1.5% |
| `assembly/diagnose_star/20` | 7.26 ms | 6.93 ms | −4.5% |
| `assembly/diagnose_star/40` | 52.2 ms | 50.3 ms | −3.7% |
| `space/diagnose_truss/60` | 0.489 ms | 0.461 ms | −5.8% |
| `space/diagnose_truss/240` | 42.2 ms | 39.4 ms | −6.5% |
| `sketch/diagnose_chain/54`, `/198` | | | +0.7%, −1.2% |
| `sketch/diagnose_chain/792`, `space/diagnose_truss/780` | | | +3.6%, +5.9% |

The last two spread by 10–15% between rounds of one build (792: 906 to
1020 ms before) and are not resolved; the first five are steady to a few
percent. (These were measured with the next commit's convergence polish
in place as well; the diagnosis does not run the polish.)

### After the convergence polish began reusing its factorisation (P2.2)

Same machine, all benchmarks, the previous commit (`dfe53b0`) and this
change alternately, three rounds each (criterion medians, 6 s of
measurement per run; rounds of one build agreed to a few percent):

| Benchmark | before | after | change |
|---|---:|---:|---:|
| `sketch/solve_chain/54` | 0.415 ms | 0.256 ms | −38% |
| `sketch/solve_chain/198` | 8.25 ms | 4.40 ms | −47% |
| `sketch/solve_chain/792` | 456 ms | 231 ms | −49% |
| `sketch/resolve_chain/54` | 0.419 ms | 0.258 ms | −38% |
| `sketch/resolve_chain/198` | 8.24 ms | 4.36 ms | −47% |
| `sketch/resolve_chain/792` | 444 ms | 226 ms | −49% |
| `sketch/solve_field/360` | 1.49 ms | 1.03 ms | −31% |
| `sketch/solve_field/3600` | 9.98 ms | 9.26 ms | −7% |
| `space/solve_truss/60` | 0.391 ms | 0.423 ms | +8% |
| `space/solve_truss/240` | 16.8 ms | 10.7 ms | −36% |
| `space/solve_truss/780` | 472 ms | 407 ms | −14% |
| `assembly/solve_chain/5` | 0.133 ms | 0.151 ms | +14% |
| `assembly/solve_chain/20` | 1.14 ms | 1.17 ms | +2.6% |
| `assembly/solve_chain/40` | 5.33 ms | 5.31 ms | −0.4% |
| `assembly/solve_star/5`, `/20`, `/40` | | | +1.6%, +2.1%, +2.4% |

Counted on the 198-parameter chain (temporary counters, not committed): a
cold solve from 0.05 off and a warm one from 1e-4 off both take two
iterations, and both then ran four polish steps, each with a new Jacobian
and a factorisation — four of the six factorisations of the solve. That
is why the warm re-solve was no cheaper; it still is not, since Newton
needs two iterations from either start, but both now cost three
factorisations' worth instead of six.

The two small regressions are not the polish. Counted the same way, the
assembly corpus (12 592 solves) and both small fixtures take exactly as
many iterations and polish steps before as after, and on the assembly
every polish is a single step. A variant whose first polish step was the
old code path verbatim (elimination, no stored factors) was as slow on
those two fixtures (+17%, +9%) and gained less elsewhere (−28% to −35% on
the 2D chains, as a second step then needs its own factorisation), so it
was not kept. What remains is how the larger function compiles, as with
the 3% noted for P2.4 above.

The first version of this change factored with `LuFactors` as it then
was, two to three times slower than the elimination: it made the assembly
chains 65–101% slower and led to the previous section.

### After ill-conditioned steps were taken by QR (P2.2)

Same machine, all benchmarks, the previous commit (`40d6f9b`) and this
change alternately, three rounds each. The fixtures are well conditioned:
the QR path is never taken on them, and every step is solved as before
(through `LuFactors`, bitwise what the elimination gives). 2D and 3D
solves are within ±5% (`sketch/solve_chain/54` −5.6%, `space/solve_truss`
60 / 240 / 780 +5.6% / −4.1% / +8.2%, the last from one round of 518 ms
against 380–393 ms in the others); the assembly solves are within ±2%
except the 5-body chain (+9%, 0.125 → 0.136 ms, one of three rounds level).
The diagnosis does not take this path; its scatter (`assembly/diagnose_star/20`
+25% from one round of 11.5 ms, `sketch/diagnose_chain/792` −16%) is the
machine.

QR on every step was measured first, against the same commit:

| Benchmark | normal equations | QR everywhere |
|---|---:|---:|
| `sketch/solve_field/360` (18 parameters per component) | 0.99 ms | +13% |
| `sketch/solve_chain/54` | 0.24 ms | +56% |
| `sketch/solve_chain/198` | 4.17 ms | +137% |
| `sketch/solve_chain/792` | 216 ms | +157% |
| `space/solve_truss/240` | 10.6 ms | +255% |
| `space/solve_truss/780` | 391 ms | +320% |
| `assembly/solve_chain/40` | 5.01 ms | +133% |

A Householder QR of `J` is four to six times the arithmetic of forming
`JᵀJ` over the non-zero entries and eliminating it, so it is kept for the
steps that need it. How often that is, counted with temporary counters:
75 of 18 317 steps in the 2D corpus, 16 of 37 781 in the assembly corpus,
17 of 41 in the 3D corpus.

### After the Jacobian was stored sparse (P2.1)

Same machine, all benchmarks, the previous commit (`02b6953`) and this
change alternately, three rounds each. The third round of this change ran
10–50% slower on every benchmark, the diagnosis ones included, which this
change does not touch; it is the machine, so the table gives the median of
the three rounds on each side.

| Benchmark | before | after | change |
|---|---:|---:|---:|
| `sketch/solve_chain/54` | 0.228 ms | 0.186 ms | −18% |
| `sketch/solve_chain/198` | 3.79 ms | 3.59 ms | −5.3% |
| `sketch/solve_chain/792` | 206 ms | 200 ms | −2.6% |
| `sketch/resolve_chain/54` | 0.225 ms | 0.186 ms | −17% |
| `sketch/resolve_chain/198` | 3.84 ms | 3.58 ms | −6.7% |
| `sketch/resolve_chain/792` | 207 ms | 197 ms | −4.6% |
| `sketch/solve_field/360` | 0.930 ms | 0.754 ms | −19% |
| `sketch/solve_field/3600` | 8.22 ms | 7.78 ms | −5.4% |
| `space/solve_truss/60` | 0.343 ms | 0.245 ms | −29% |
| `space/solve_truss/240` | 9.57 ms | 8.42 ms | −12% |
| `space/solve_truss/780` | 369 ms | 347 ms | −6.1% |
| `assembly/solve_chain/5`, `/20`, `/40` | | | −3.3%, −3.6%, −5.2% |
| `assembly/solve_star/5`, `/20`, `/40` | | | −4.6%, −3.9%, −6.3% |

The diagnosis benchmarks are +0.1% to +6.3% on the medians, with the
rounds of the two sides overlapping (`sketch/diagnose_chain/198` 8.78–9.18
ms before, 8.84–9.42 after, leaving out the slow round); their code is not
part of this change.

Where the time went before, from temporary timers in the Newton loop
(release build, per solve, not committed): on the 54-parameter chain the
dense Jacobian — zeroing it, filling it through the hash map, gathering its
non-zero entries three times, weighting it, and scanning every column of
every row to form the normal equations — was a third of the solve, and the
factorisation 28%; on the 240-parameter truss the factorisation was 72%
and the dense passes 21%. The factorisation is what is left: it is now 39%
of the 54-parameter chain and 83% of the 240-parameter truss, and it is
why the largest fixtures gain least.

### After the normal matrix and the layout stopped allocating per row (P2.1)

Same machine, all benchmarks, the previous commit (`9ecc6b4`) and this
change alternately, three rounds each. This run was noisier than the
previous one (rounds of one build differ by 15–20%), so the table gives
medians and the range of the rounds.

| Benchmark | before | after | change | rounds overlap |
|---|---:|---:|---:|---|
| `sketch/solve_chain/54` | 0.213 ms | 0.155 ms | −27% | no |
| `sketch/solve_chain/198` | 3.98 ms | 3.69 ms | −7.3% | yes |
| `sketch/solve_chain/792` | 224 ms | 229 ms | +2.6% | yes (195–242 / 194–252) |
| `sketch/resolve_chain/54` | 0.211 ms | 0.161 ms | −24% | no |
| `sketch/solve_field/360` | 0.833 ms | 0.549 ms | −34% | no |
| `sketch/solve_field/3600` | 7.87 ms | 5.52 ms | −30% | no |
| `space/solve_truss/60` | 0.258 ms | 0.172 ms | −34% | no |
| `space/solve_truss/240` | 9.58 ms | 8.76 ms | −8.6% | yes |
| `space/solve_truss/780` | 410 ms | 428 ms | +4.3% | yes (409–450 / 356–448) |
| `assembly/solve_chain/5`, `/20`, `/40` | | | −23%, −24%, +4.9% | no, no, yes |
| `assembly/solve_star/5`, `/20`, `/40` | | | −26%, −31%, −25% | no |
| diagnosis benchmarks | | | −2% to −25% (one +9.7%) | mostly yes |

Allocations per solve, counted with a temporary counting allocator: 644 →
359 on the 54-parameter chain, 3 068 → 733 on the 240-parameter truss,
613 → 311 on the 5-body assembly chain.

The large fixtures were settled by timing the factorisation alone, the
old row-of-vectors layout against the flat one on the same banded matrix,
alternately, five runs each in one binary (median, building the matrix
included): 1.91 → 0.83 µs at n = 18, 15.8 → 10.8 µs at 54, 637 → 476 µs
at 200, 37.8 → 36.5 ms at 790. The flat layout is no slower anywhere, so
the +3–5% medians above are the machine. The diagnosis gains because its
Gram system is factored by the same code.

A first quick run with only the flat matrix (the layout as before) gained
3–15% on the small fixtures; the rest of the gain at that size is the
layout, which for the rigid family had grown a fresh vector for every row
of every constraint, several reallocations each.

### Components on several threads, feature `rayon` (P2.7)

Same machine (24 threads), all benchmarks, three builds alternately, three
rounds each: the previous commit (`5cac1d4`), this change with default
features, and this change with `--features rayon`. Rounds of one build
agreed to a few percent; medians.

| Benchmark | components | before | `rayon` | change |
|---|---:|---:|---:|---:|
| `sketch/solve_field/360` | 20 | 0.559 ms | 0.329 ms | −41% |
| `sketch/solve_field/3600` | 200 | 5.13 ms | 1.86 ms | −64% |
| `assembly/solve_star/40` | 41 | 0.578 ms | 0.500 ms | −14% |
| `assembly/solve_star/20` | 21 | 0.280 ms | 0.300 ms | +7.3% |
| `assembly/solve_star/5` | 6 | 0.0732 ms | 0.0838 ms | +14% |
| `assembly/solve_chain/5` | 2 | 0.0735 ms | 0.0772 ms | +5.0% |
| one-component 2D and 3D solves | 1 | | | −1% to +6% |

The 20- and 5-body stars are below the 192 equations at which work is
shared out, so they take the sequential path; what they pay is the lock
the rigid family's evaluation cache takes with the feature (one per
constraint evaluation, never contended), and how the larger build
compiles. The one-component solves are within the scatter of the rounds
(`space/solve_truss/780` 349–377 ms with the feature against 344–345
without, its largest spread).

How the task size was chosen (quick runs of a timing driver, not
criterion; each column against the sequential solve of the same run):

| | one task per component | tasks ≥ 64 equations | ≥ 96 | ≥ 128 |
|---|---:|---:|---:|---:|
| 2 rectangles (36 equations) | +60% | sequential | sequential | sequential |
| 8 rectangles (144) | +37% | sequential | sequential | sequential |
| 20 rectangles (360) | ±0 | −21% | −25% | −8% |
| 200 rectangles (3 600) | −30% | −47% | −44% | −47% |
| 40 grounded bodies | | −14% | −13% | −11% |
| 80 grounded bodies | | −10% | −13% | −17% |
| 2 grounded bodies | +210% | sequential | sequential | sequential |

The tasks share the equations out evenly, one per 96 and at most one per
thread. Waking a thread of the pool costs tens of microseconds on this
machine, which is two to ten small components' worth of work; one task
per component spends more on that than it saves. At 128, 20 rectangles
make two tasks, and the larger sets the time.

### After the trivial equations of a 2D solve were eliminated (P3.1)

Same machine, all benchmarks, the previous commit (`d1bf6e1`) and this
change alternately, three rounds each; medians, rounds of one build within
a few percent of each other.

| Benchmark | before | after | change |
|---|---:|---:|---:|
| `sketch/solve_chain/54` | 0.137 ms | 0.0405 ms | −70% |
| `sketch/solve_chain/198` | 3.12 ms | 0.142 ms | −95% (22×) |
| `sketch/solve_chain/792` | 198 ms | 0.770 ms | −99.6% (257×) |
| `sketch/resolve_chain/54` | 0.136 ms | 0.0399 ms | −71% |
| `sketch/resolve_chain/198` | 3.08 ms | 0.143 ms | −95% |
| `sketch/resolve_chain/792` | 199 ms | 0.751 ms | −99.6% |
| `sketch/solve_field/360` | 0.531 ms | 0.307 ms | −42% |
| `sketch/solve_field/3600` | 5.21 ms | 3.46 ms | −34% |
| `sketch/diagnose_*` | | | −0.3% to −6.7% (not changed) |
| `space/solve_truss/60`, `/240`, `/780` | | | +1.5%, +2.9%, +2.7% |
| `assembly/solve_chain/5`, `/20`, `/40` | | | +9.5%, +3.7%, +4.7% |
| `assembly/solve_star/*` | | | −0.7% to 0.0% |
| `space/diagnose_*`, `assembly/diagnose_*` | | | −5.5% to +5.0% |

The fixtures are rectangles, the friendliest case there is: of a
rectangle's 18 parameters the elimination leaves 2 unknowns (the x of the
right side and the y of the top, under the two lengths), so the 792
parameter chain is solved over 88 columns and its dense factorisation all
but disappears. Over the whole 2D corpus the unknowns fall by 88%, but
the angle family keeps all of them; sketches made of distances and angles
gain nothing. The fields of independent rectangles gain less because what
is left per component is the fixed cost of laying it out.

The 3D and rigid-pose families do not eliminate anything, and their
iteration counts are unchanged (the assembly corpus is identical). What
the change adds to their solves is, per component, one pass over its
equations asking whether any is an alias (each call returns `None` at
once), a check that its parameters are finite, and the layout split into
two functions; their Newton iterations run the same code. The pass was
not timed on its own, and the cause of the 0.1–0.2 ms the assembly chain
and the 3D truss lost in all three rounds was not looked for; differences
of this size between builds of unchanged code have been seen on these
fixtures before (P2.2, P2.7 above).

### After a 2D sketch began keeping its structure between solves (P3.4)

Same machine, the previous commit (`491d1cc`) and this change alternately,
three rounds each, medians. The 2D solves and the assembly solves are from
a run of the final code; the diagnosis and 3D rows from a run of the
version just before it (the same apart from not keeping a copy of each
component's column listing), which moved them by −1.6% to +3.6% except
`assembly/diagnose_star/5` and `/40` (+8.4%, +4.6%, all three rounds).
Those two were not measured again with the final code, and why they
moved was not looked into.

| Benchmark | before | after | change |
|---|---:|---:|---:|
| `sketch/resolve_chain/54` | 0.0403 ms | 0.0206 ms | −49% |
| `sketch/resolve_chain/198` | 0.148 ms | 0.0732 ms | −50% |
| `sketch/resolve_chain/792` | 0.768 ms | 0.461 ms | −40% |
| `sketch/solve_chain/54`, `/198`, `/792` | | | +2.1%, +1.0%, +0.2% |
| `sketch/solve_field/360`, `/3600` | | | +2.4%, −4.0% |
| `assembly/solve_chain/*`, `assembly/solve_star/*` | | | −3.0% to +2.5% |

`resolve_chain` solves a sketch that was solved once before it was
copied, so the copy carries the kept structure; `solve_chain` and
`solve_field` solve a sketch that never was, and pay for making it. A
first version of this change made a cold `solve_field/3600` 33% slower:
each kept layout held a column map as long as the highest column of the
component, a few thousand entries for each of 200 components of 18. It
now spans only the component's own columns.

### After a component began to be solved block by block (P3.2)

Same machine, all benchmarks, the previous commit (`f5bdd23`) and this
change alternately, three rounds each, medians.

| Benchmark | before | after | change |
|---|---:|---:|---:|
| `sketch/resolve_chain/54` | 0.0210 ms | 0.0118 ms | −44% |
| `sketch/resolve_chain/198` | 0.0734 ms | 0.0395 ms | −46% |
| `sketch/resolve_chain/792` | 0.472 ms | 0.158 ms | −67% |
| `sketch/solve_chain/54` | 0.0419 ms | 0.0524 ms | +25% |
| `sketch/solve_chain/198` | 0.145 ms | 0.181 ms | +25% |
| `sketch/solve_chain/792` | 0.791 ms | 0.719 ms | −9.2% |
| `sketch/solve_field/360` | 0.328 ms | 0.388 ms | +18% |
| `sketch/solve_field/3600` | 3.40 ms | 4.15 ms | +22% |
| `space/*`, `assembly/solve_*`, the diagnoses | | | −2.6% to +4.3% |
| `assembly/solve_chain/5`, `assembly/diagnose_star/5` | | | +7.5%, +8.8% |

A rectangle falls into blocks of one or two unknowns after the
elimination. A re-solve finds the blocks laid out in the kept plan and
solves each by a few dense Newton steps; a first solve (`solve_chain`,
`solve_field`, a sketch never solved before) pays for decomposing the
component and laying out every block, which on these small components
costs more than the whole solve it replaces. The 3D benchmark truss is
braced (structurally over-determined) and is not split; neither are the
assemblies. Their two smallest fixtures moved by +7.5% and +8.8%, as they
have before on changes that did not touch them (P2.7, P3.4); not looked
into. Quick runs before this one had put the
first-solve cost at +10–17%; these three rounds agree with one another
and say +18–25%.

The plan's target for P3, a sketch of 500 entities re-solved after one
dimension edit in under 1 ms at the median, measured with a temporary
driver (a chain of 100 rectangles, 1 800 parameters, solved, then one
width changed and the sketch re-solved, 2 000 times): p50 248 µs and p90
318 µs at `f5bdd23`, p50 170 µs and p90 213 µs after this change.

The case the change is for is in `tests/hard_cases.rs`: a serial truss
perturbed by 0.2 took 12–27 s at 200 and 260 points without converging
and now returns to where it was drawn in at most 2 ms.

## Corpus gates

Wall time of the metric gates in `tests/`, same machine.

| Gate | 0.1.0 | P0 | P1.1 |
|---|---:|---:|---:|
| `corpus_metrics_within_thresholds` (2D, 320 cases), unoptimised | 6.2 s | 2.4 s | 2.4 s |
| `assembly_metrics_within_thresholds` (333 cases), unoptimised | 411 s | 69 s | 38 s |
| `assembly_metrics_within_thresholds`, optimised | 21.0 s | 1.7 s | 1.5 s |

## Reading the numbers

- **Where the P0 speed-up came from.** Almost all of it is one change: the
  normal equations `JᵀJ` are accumulated over the non-zero Jacobian entries
  instead of over every pair of columns. The results are bitwise the same.
- **The single-component solve is still cubic.** A roughly four-fold
  increase in parameters costs about 20× (54 → 198) and about 47×
  (198 → 792): the dense Gaussian elimination now dominates. One connected
  component of roughly 800 parameters takes a third of a second; that is the
  practical ceiling until the factorisation is sparse.
- **Independent components scale about linearly.** Ten times the rectangles
  (360 → 3600 parameters) costs about 7×.
- **A warm re-solve costs as much as a cold solve.** On the rectangle chain
  Newton needs two iterations from 1e-4 off as from 0.05 off, so there is
  nothing to save. What made both expensive was the convergence polish,
  four factorisations after the tolerance was met; it now factors once,
  and both take about half the time (P2.2 above).
- **Diagnosis is now the slow half.** Diagnosing the 792-parameter component
  (767 ms) takes twice as long as solving it, and with 255 redundant rows
  the 780-parameter truss takes 2.4 s. The dense column-pivoted QR was not
  touched in P0.
- **A hard case that is deliberately not a fixture.** Without its braces the
  truss is a serial chain where every point hangs off the three before it.
  From a 0.05 perturbation the solver needs 5 iterations at 20 points, 9 at
  80, 17 at 120, and does not converge within 100 at 160 or at 260 points
  (it does at 200, in 35). It is a conditioning problem for a future
  trust-region step to win, and a good corpus case for it.

## Drag frames (P5.1, 2026-11-15, release)

Not criterion: `report_drag_frames` in `tests/drag.rs` times whole frames
of the scripted drags (`cargo test --release --all-features --test drag --
--ignored --nocapture`). Median / 99th percentile per frame, with what the
same drag cost before the API existed:

| drag | drag API | cursor into the parameters | temporary `Fixed` |
|---|---|---|---|
| rectangle corner, 5 entities | 0.017 / 0.043 ms | 0.004 / 0.005 | 0.009 / 0.010 |
| four-bar linkage, 4 points | 0.013 / 0.025 ms | 0.012 / 0.014 | 0.059 / 0.098 |
| tangent circle chain, 5 circles | 0.038 / 0.042 ms | 0.011 / 0.012 | 0.016 / 0.025 |
| 40 free rectangles, 200 entities | 19.8 / 23.8 ms | 0.083 / 0.099 | 0.206 / 0.277 |

The first three are inside the 1 ms frame budget P5.6 aims at and the last
one is two orders of magnitude outside it. The frame's corrector is the
ordinary solve, with the alias classes and the blocks of the structural
plan; its predictor factors the normal equations of the whole component
densely (about 600 columns there), once per substep. Reusing that
factorisation between substeps and frames, and restricting it to the blocks
the drag reaches, is P5.6.

### After P5.5 (the edge of reach, 2026-11-27)

The predictor works over the singular directions of the handle map and
checks each substep against the map at its end, which the next substep —
and the next frame — starts from. Medians of three rounds of
`report_drag_frames`, each round both trees one after the other (base
`06ff9ee`):

| drag | p50 before → after (ms) | p99 before → after (ms) |
|---|---|---|
| rectangle corner round a loop | 0.017 → 0.014 | 0.028 → 0.029 |
| rectangle corner through zero width | 0.016 → 0.015 | 0.099 → 0.081 |
| four-bar along its arc | 0.012 → 0.011 | 0.022 → 0.019 |
| four-bar pulled out of reach | 0.021 → 0.067 | 0.040 → 0.093 |
| tangent circle chain round a loop | 0.037 → 0.034 | 0.045 → 0.040 |
| 40 free rectangles, 200 entities | 17.2 → 19.7 | 19.6 → 35.0 |

The rounds of the 200-entity drag spread 17.1–26.2 ms before and
17.4–20.6 after, so its median is within the noise; its 99th percentile
is the drag's first frame, which has no map kept from a frame before and
computes one at each end. The four-bar out of reach is the cost of
working the edge: finite differences for the slope of the mobility near
it, and refused tries.

### After P5.6 (the frame budget, 2026-12-01)

The handle map factors its regularised normal equations by a sparse
Cholesky — minimum-degree order, the analysis of the pattern kept for the
length of the drag — instead of densely, and `begin_drag` takes the first
map. Medians of three rounds of `report_drag_frames`, each round both
trees one after the other (base `537d7f4`):

| drag | p50 before → after (ms) | p99 before → after (ms) |
|---|---|---|
| rectangle corner round a loop | 0.019 → 0.016 | 0.032 → 0.038 |
| rectangle corner through zero width | 0.021 → 0.016 | 0.144 → 0.089 |
| four-bar along its arc | 0.012 → 0.015 | 0.023 → 0.027 |
| four-bar pulled out of reach | 0.080 → 0.076 | 0.094 → 0.152 |
| tangent circle chain round a loop | 0.038 → 0.042 | 0.045 → 0.071 |
| 40 free rectangles, 200 entities | 20.9 → 0.262 | 42.6 → 0.500 |

The small drags move by a few microseconds either way between rounds
(the four-bar out of reach 0.081–0.161 ms at the 99th percentile before,
0.101–0.203 after); the tangent circle chain is slower in each of the
three rounds, by about 4 µs.

New criterion groups (`benches/solve.rs`), forty rectangles in one
component (642 parameters) dragged by the far corner: free, or braced
(each diagonal held, so that the corrector iterates). `drag_frame` is a
frame in the middle of a drag, the cursor going back and forth between
two places 0.07 apart; `drag_begin` is `begin_drag`. One run each tree:

| bench | before | after |
|---|---:|---:|
| `sketch/drag_frame/free/642` | 41.4 ms | 0.552 ms |
| `sketch/drag_frame/braced/642` | 340.7 ms | 23.0 ms |
| `sketch/drag_begin/free/642` | 0.114 ms | 0.925 ms |
| `sketch/drag_begin/braced/642` | 0.127 ms | 0.970 ms |

On this machine criterion reads about twice what the report does for
the same frames, before and after alike (the report times bursts of a
few dozen frames, criterion keeps a core busy for seconds), so compare
within one table. The braced frame is outside the 1 ms budget: its
corrector solves the component at every substep, about 1 ms each, and
the walk takes all eight substeps.

### After the minimum-norm step left out empty rows (P5.6, 2026-12-01)

The QR of a minimum-norm Newton step runs over the rows of `J` that have
an entry; a 2D component solved over alias classes lays out the rows its
classes absorb empty, ten to one on the braced chain. Medians of three
rounds, each round both trees one after the other (base `024b796`):

| bench | before | after | change |
|---|---:|---:|---:|
| `sketch/solve_chain/54` | 0.0450 ms | 0.0482 ms | +7.1% |
| `sketch/solve_chain/198` | 0.1550 ms | 0.1562 ms | +0.8% |
| `sketch/solve_chain/792` | 0.657 ms | 0.663 ms | +0.8% |
| `sketch/resolve_chain/54` | 0.0118 ms | 0.0117 ms | −0.8% |
| `sketch/resolve_chain/198` | 0.0385 ms | 0.0386 ms | +0.3% |
| `sketch/resolve_chain/792` | 0.151 ms | 0.153 ms | +1.4% |
| `sketch/solve_field/360` | 0.347 ms | 0.345 ms | −0.4% |
| `sketch/solve_field/3600` | 3.59 ms | 3.56 ms | −0.7% |
| `sketch/drag_frame/free/642` | 0.444 ms | 0.444 ms | 0.0% |
| `sketch/drag_frame/braced/642` | 16.8 ms | 5.23 ms | −68.9% |
| `sketch/drag_begin/free/642` | 0.697 ms | 0.705 ms | +1.2% |
| `sketch/drag_begin/braced/642` | 0.777 ms | 0.793 ms | +2.0% |

`solve_chain/54` is slower in each round (0.0450 / 0.0450 / 0.0453 before,
0.0482 / 0.0481 / 0.0483 after) but never reaches the step that changed
(counted: no call); a build-layout effect like the ones noted before on
the smallest fixtures, not looked into further. The drags of
`report_drag_frames` are within the noise (40 free rectangles 0.237 →
0.244 ms, the others within a few microseconds either way). The braced
drag's frames came out slower in this session's earlier runs (23.0 ms
before this change, in the table above): the machine's readings drift
between sessions of runs, which is why each comparison here is made
within one interleaved run.

## Diagnosis after the row relations came from the rank factor (2026-12-03)

Criterion, median of three alternating rounds (1 s warm-up, 4 s
measurement), against `f338aff`:

| Benchmark | before | after | |
|---|---:|---:|---:|
| `sketch/diagnose_chain/54` | 0.203 ms | 0.199 ms | −2% |
| `sketch/diagnose_chain/198` | 8.38 ms | 8.89 ms | +6% |
| `sketch/diagnose_chain/792` | 796 ms | 814 ms | +2% |
| `space/diagnose_truss/60` | 0.393 ms | 0.313 ms | −21% |
| `space/diagnose_truss/240` | 33.9 ms | 27.5 ms | −19% |
| `space/diagnose_truss/780` | 2533 ms | 1486 ms | −41% |
| `assembly/diagnose_star/5` | 0.285 ms | 0.225 ms | −21% |
| `assembly/diagnose_star/20` | 5.94 ms | 4.89 ms | −18% |
| `assembly/diagnose_star/40` | 44.2 ms | 37.3 ms | −16% |

The chains have no dependent row, so the changed code does not run on them;
their rounds overlap (8.3–9.1 against 8.2–9.5 ms at 198 parameters).

`status()` of rectangles joined in a row, each with a pair of sides also
held equal (a quick measurement, best of five):

| Rectangles | before | redundant found | after | redundant found |
|---:|---:|---:|---:|---:|
| 2 | 1.42 ms | 3 of 6 | 0.228 ms | 6 of 6 |
| 8 | 40.2 ms | 0 of 24 | 7.30 ms | 24 of 24 |
| 25 | 4672 ms | 3 of 75 | 195 ms | 75 of 75 |

## After the review of 2026-12-03

Criterion, median of three alternating rounds (1 s warm-up, 4 s measurement),
against `bf2e617`. The 2D solves and drags are from a second run, after the
last change of the round (the size of a component is looked for only until it
is known to be one); before that change the warm re-solves were 3–5% slower
than `bf2e617`, everything else as below.

| Benchmark | before | after | |
|---|---:|---:|---:|
| `sketch/resolve_chain/54` | 16.1 µs | 13.7 µs | −15% |
| `sketch/resolve_chain/198` | 53.0 µs | 39.9 µs | −25% |
| `sketch/resolve_chain/792` | 203 µs | 156 µs | −23% |
| `sketch/solve_chain/54` | 50.7 µs | 44.6 µs | −12% |
| `sketch/solve_chain/198` | 207 µs | 184 µs | −11% |
| `sketch/solve_chain/792` | 833 µs | 777 µs | −7% |
| `sketch/solve_field/3600` | 4.77 ms | 4.43 ms | −7% |
| `sketch/drag_frame/free/642` | 0.588 ms | 0.480 ms | −18% |
| `sketch/drag_frame/braced/642` | 6.10 ms | 6.05 ms | −1% |
| `sketch/diagnose_chain/54` | 0.259 ms | 0.233 ms | −10% |
| `sketch/diagnose_chain/792` | 925 ms | 887 ms | −4% |
| `space/solve_truss/60` | 0.210 ms | 0.188 ms | −11% |
| `space/solve_truss/780` | 383 ms | 381 ms | 0% |
| `space/diagnose_truss/60` | 0.329 ms | 0.265 ms | −19% |
| `space/diagnose_truss/780` | 1704 ms | 1605 ms | −6% |
| `assembly/solve_chain/5` | 85.3 µs | 71.1 µs | −17% |
| `assembly/solve_star/40` | 0.640 ms | 0.542 ms | −15% |
| `assembly/diagnose_star/5` | 0.239 ms | 0.177 ms | −26% |
| `assembly/diagnose_star/40` | 39.6 ms | 36.6 ms | −8% |

`status()` where there are redundancies, median of seven, one process per
tree:

| System | before | after |
|---|---:|---:|
| 2 / 8 / 25 rectangles joined in a row, a pair of sides held equal in each | 0.47 / 9.1 / 226 ms | 0.16 / 4.6 / 131 ms |
| 8 / 40 such rectangles apart | 0.70 / 3.9 ms | 0.44 / 2.3 ms |
| 8 / 40 / 100 lines on one fixed point, a distance too many on each | 0.40 / 11.6 / 193 ms | 0.26 / 12.7 / 214 ms |
| 5 / 20 / 40 bodies pinned to the ground by three points each | 0.55 / 9.9 / 71 ms | 0.21 / 6.2 / 41 ms |

The lines on one point are the case the removed cutting into pieces was best
at: a hundred small problems are now one large one.

## After the 2D vocabulary of P6 (2026-12-04)

Ellipses, curve lengths, the everyday constraints, splines and limits. Every
solve that could be posed before gives what it gave, to the last bit (but for
lengths along an elliptical arc and contacts stopped at the end of an arc, new
in this round); this is what they cost now. Criterion, median of five
alternating rounds (1 s warm-up, 3 s measurement), against `576978d`.

| Benchmark | before | after | |
|---|---:|---:|---:|
| `sketch/resolve_chain/54` | 13.4 µs | 14.9 µs | +12% |
| `sketch/resolve_chain/198` | 40.2 µs | 46.9 µs | +17% |
| `sketch/resolve_chain/792` | 154 µs | 181 µs | +18% |
| `sketch/solve_chain/54` | 43.2 µs | 42.1 µs | −3% |
| `sketch/solve_chain/198` | 198 µs | 196 µs | −1% |
| `sketch/solve_chain/792` | 815 µs | 780 µs | −4% |
| `sketch/solve_field/360` | 419 µs | 459 µs | +9% |
| `sketch/solve_field/3600` | 4.44 ms | 4.35 ms | −2% |
| `sketch/drag_begin/free/642` | 0.836 ms | 0.844 ms | +1% |
| `sketch/drag_begin/braced/642` | 0.955 ms | 0.976 ms | +2% |
| `sketch/drag_frame/free/642` | 0.510 ms | 0.510 ms | 0% |
| `sketch/drag_frame/braced/642` | 6.20 ms | 6.39 ms | +3% |
| `sketch/diagnose_chain/54` | 0.239 ms | 0.250 ms | +4% |
| `sketch/diagnose_chain/198` | 9.76 ms | 10.0 ms | +3% |
| `sketch/diagnose_chain/792` | 946 ms | 1036 ms | +9%, one round of the five at 1566 |

The warm re-solve is the one that is slower beyond the noise of the rounds. It
is the shortest solve there is, and the benchmark takes it on a sketch that was
just cloned: a `Constraint` is 72 bytes where it was 48 (a control point is
named by its spline and its index) and an `Entity` 40 where it was 32. Solved
over and over in place, the same sketch takes 7–10% longer, about half of it
since the splines and half since the limits. What was tried: naming a control
point in eight bytes fewer (some 6% of the benchmark, nothing in place; not
worth an index that is not a `usize`), and taking the ends of a spline out of
the question of where a point is stored (nothing). What was kept: the role of
each constraint is worked out once per solve instead of at every evaluation
(about 3%), and a constraint's points and entities are listed without
allocating, which took a drag frame from 10% slower back to where it was.

## With the rows that have a column to themselves taken out (2026-12-04)

A row that has a column no other row has is met by it whatever the others do.
The shortest step of an under-constrained component (`min_norm_step`), the
factor of the diagnosis (`Component`) and the null space behind the motions are
worked out on the rest (`numerics::own_columns`, `numerics::peel`). Criterion,
median of five alternating rounds, against `e602591`; what is not listed is
within 5% either way.

| Benchmark | before | after |
|---|---:|---:|
| `sketch/diagnose_chain/54` | 0.202 ms | 0.048 ms |
| `sketch/diagnose_chain/198` | 8.10 ms | 0.333 ms |
| `sketch/diagnose_chain/792` | 783 ms | 6.6 ms |
| `sketch/drag_frame/braced/642` | 5.20 ms | 1.43 ms |

By hand, medians of five: a rigid group of 200 lines (800 parameters, three
freedoms) and a pattern of 200 holes round a centre.

| | before | after |
|---|---:|---:|
| group: a dimension changed | 1005 ms | 1.1 ms |
| group: a frame of a drag | 4355 ms | 2.1 ms |
| group: `diagnose()` / `status()` | 400 / 1583 ms | 7.0 / 11.4 ms |
| pattern: one of the copies dragged, a frame | 66 ms | 0.44 ms |
| pattern: `diagnose()` | 326 ms | 3.2 ms |

## With sparse steps for large systems (2026-12-04)

From 128 free columns in a component on (64 since 2026-12-05, which takes a linkage
of 20 bodies with four loops from 71 to 8 ms) the Gauss–Newton step is taken with a
sparse factorisation (`src/sparse_step.rs`). Criterion, median of three
alternating rounds, against `704d2a8`; what is not listed is within the noise.

| Benchmark | before | after |
|---|---:|---:|
| `assembly/solve_chain/40` | 4.14 ms | 1.66 ms |
| `space/solve_truss/240` | 7.59 ms | 2.21 ms |
| `space/solve_truss/780` | 365 ms | 8.80 ms |

By hand, median of three, from poses 0.02 off: how long one solve takes, and one
of what is solved already.

| Bodies | 100 | 500 | 1000 |
|---|---:|---:|---:|
| chain of the old mates, before | 72 / 18 ms | 82 / 14 s | |
| the same, after | 3.3 / 2.6 ms | 19 / 13 ms | 39 / 30 ms |
| chain of hinges, each driven | 4.2 / 3.2 ms | 23 / 18 ms | 51 / 36 ms |
| chain of hinges, free | 3.4 / 3.1 ms | 17 / 13 ms | 40 / 27 ms |
| the same, braced over every eight | 4.4 / 2.9 ms | 22 / 18 ms | 47 / 36 ms |
| tower of redundant parallelograms | 5.0 / 3.2 ms | 40 / 17 ms | 120 / 32 ms |

The crossing with the dense factorisations is between 20 and 25 bodies. (The
diagnosis was still dense then: of 200 bodies 0.9 s for the chain of mates, 3.1 s
for that of driven hinges, 8.3 s for the tower.)

## With a sparse elimination for the diagnosis (2026-12-05)

The rank, the dependent rows and the free motions come from `src/elimination.rs`.
Criterion, median of three alternating rounds, against `0c26a0e`; the machine was
busy, so only the sizes count.

| Benchmark | before | after |
|---|---:|---:|
| `assembly/diagnose_star/5` | 198 µs | 153 µs |
| `assembly/diagnose_star/20` | 5.7 ms | 0.7 ms |
| `assembly/diagnose_star/40` | 43 ms | 1.7 ms |
| `sketch/diagnose_chain/54` | 55 µs | 53 µs |
| `sketch/diagnose_chain/198` | 501 µs | 246 µs |
| `sketch/diagnose_chain/792` | 7.5 ms | 1.0 ms |
| `space/diagnose_truss/60` | 332 µs | 351 µs |
| `space/diagnose_truss/240` | 30 ms | 4.5 ms |
| `space/diagnose_truss/780` | 2.1 s | 72 ms |

By hand, one call each, at the solved pose, in ms. Before, of 100 and of 200 bodies:
`diagnose_assembly` 87 to 445 and 830 to 9500, `assembly_status` of 100 127 to 900.

| Bodies | 100 | 500 | 1000 |
|---|---:|---:|---:|
| `diagnose_assembly`: chain of the old mates | 3.4 | 26 | 87 |
| chain of hinges, each driven | 1.8 | 11 | 17 |
| chain of hinges, free | 1.3 | 8.0 | 16 |
| tower of redundant parallelograms | 4.4 | 33 | 96 |
| `assembly_status`: the same four | 6.8 / 3.0 / 3.3 / 8.4 | 51 / 20 / 35 / 83 | 167 / 41 / 116 / 243 |
| `assembly_freedoms` | 2.3 to 6.7 | 10 to 44 | 28 to 163 |
| `would_add`, the first and each after | 3 to 8, 2 to 5 | 13 to 59, 8 to 31 | 40 to 270, 26 to 133 |
| `assembly_sensitivities` | 1.6 to 5.5 | 8 to 33 | 20 to 166 |

## Assemblies on the move (2026-12-05)

`rigid3d::Motion`: a frame of a tower of parallelograms (one freedom, redundant
loops), back and forth between two places 0.02 rad apart, driven by its first arm
and dragged by what is on top. Criterion, median of three rounds. The 2D drag
frames, `assembly/solve_*` and `sketch/solve_chain` are within the noise of `7d35e48`
(five alternating rounds; the planar assemblies no longer slow down over repeated
solves, which these do not show).

| Benchmark | time |
|---|---:|
| `assembly/drive_frame/3` | 126 µs |
| `assembly/drive_frame/39` | 4.7 ms |
| `assembly/drag_frame/3` | 300 µs |
| `assembly/drag_frame/39` | 7.3 ms |

By hand, median of 30 frames, in ms: a chain of hinges dragged by its end, a tower of
parallelograms driven by its first arm.

| Bodies | 4 | 13 | 40 | 100 | 301 |
|---|---:|---:|---:|---:|---:|
| chain, drag | 0.19 | 1.3 | 3.8 | 9.8 | 25 |
| chain, drive | 0.11 | 0.68 | 2.7 | 4.9 | 15 |
| tower, drive | 0.08 | 0.78 | 2.6 | 7.2 | 48 |

## A tightly coupled grid and a long chain, by hand (2026-12-16)

The probes of `docs/COMMERCIAL_GAP_ANALYSIS_20261205.md` (appendix A.2 and
A.3, a crate of their own outside the repository, its own release profile)
run on this machine (Intel i7-13700, Windows 11 Pro, `rustc 1.99.1`) against
`d68973b` and against `b12a530`, where they were first measured on another
machine. Five alternating rounds, median, in ms.

A grid of n × n points, a distance of 1 along every edge, a corner and its
two neighbours held: one component that nothing eliminates, the full Newton
path (27–28 iterations from the same start on both).

| Parameters | Equations | Cold solve | (`b12a530`) | Solved again | `diagnose()` | `status()` | (`b12a530`) |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 200 | 183 | 1.33 | 1.33 | 0.68 | 0.53 | 1.13 | 1.08 |
| 800 | 763 | 6.09 | 6.23 | 4.09 | 3.08 | 6.88 | 6.32 |
| 1800 | 1743 | 16.3 | 17.8 | 11.9 | 8.25 | 20.2 | 20.1 |
| 3200 | 3123 | 40.1 | 39.8 | 25.5 | 21.2 | 51.8 | 48.6 |
| 5000 | 4903 | 82.1 | 78.6 | 51.0 | 40.7 | 97.2 | 94.3 |

Dragging the middle point of the 800-parameter grid, 20 frames: mean 18.4,
largest 20.9 (19.7 and 23.8 on `b12a530`).

A chain of n points, each 1 from the last, the first held (n − 1 freedoms):

| Points | Parameters | `diagnose()` | `status()` | `freedoms()` | `mobility()` |
|---:|---:|---:|---:|---:|---:|
| 100 | 200 | 0.20 | 0.28 | 0.81 | 0.10 |
| 200 | 400 | 0.21 | 0.55 | 1.48 | 0.28 |
| 400 | 800 | 0.47 | 1.22 | 3.12 | 0.57 |
| 1000 | 2000 | 1.04 | 3.22 | 8.42 | 1.90 |
| 2000 | 4000 | 1.99 | 8.65 | 17.3 | 5.27 |

The two commits are level: the cold solve moves either way by up to a tenth,
the chain's figures by up to a sixth (a quarter on the smallest), with no
direction kept across the sizes, but for the grid's `status()`, 1–9% slower
at every size on `d68973b` (not looked into). The cold solve of 5000
parameters is 1.6 times the 50 ms the plan set for it (P2), as it was on the
other machine (82.8 ms).

## The queries on large models (2026-12-16)

By hand, release, one run each, in ms, on the fixtures of `benches/common`
(the 2D chain solved, a second length given to its first bottom for the
conflict; the truss and the assembly chain solved). What an agent asks.

| | `diagnose` | `conflicts` | `advise` | `infer` | `alternatives` (8, 32) | `derivatives` before → after |
|---|---:|---:|---:|---:|---:|---:|
| 2D chain, 198 parameters | 1.7 | 2.1 | 7.1 | 1.1 | 84 | — |
| 2D chain, 792 | 4.8 | 7.2 | 24 | 13 | 2 778 | 27 → 4.6 |
| 2D chain, 1800 | 11 | 16 | 1 053 | 2 510 | 64 344 | 77 → 22 |
| 3D truss, 180 | 2.2 | 2.0 | 3.7 | 6.4 | 537 | 182 → 54 |
| 3D truss, 360 | | | | | 1 149 | 2 915 → 838 |
| 3D truss, 780 | 46 | 45 | 86 | 284 | 7 700 | 73 876 → 53 462 |
| assembly chain, 100 bodies | 1.5 | 8.0 | 7.2 | | 473 | 148 → 7.2 |
| assembly chain, 250 | | | | | 1 957 | 1 085 → 39 |
| assembly chain, 500 | 11 | 31 | 42 | | 5 580 | 7 919 → 163 |

The derivatives read the slope of each row's value and the relations of the
rows once per component, not once per parameter: the same numbers to the last
bit (eight fixtures of the three families compared), from 3 to 48 times
faster. What is left on the braced truss is the shortest coefficients of each
parameter, a conjugate-gradient projection over its hundreds of relations.
`alternatives` is a few dozen whole solves from scattered starts, and costs
that.

### Inference and derivatives, again (2026-12-17)

The same fixtures, this machine, one run each, in ms, before and after.

| | `infer` | `derivatives` | its entries | per entry, µs |
|---|---:|---:|---:|---:|
| 2D chain, 198 parameters | 1.5 → 0.9 | 0.5 → 0.6 | 583 | 1.0 |
| 2D chain, 792 | 14.0 → 3.7 | 4.2 → 5.1 | 8 866 | 0.58 |
| 2D chain, 1800 | 1 167 → 12 | 19.8 → 26 | 45 350 | 0.58 |
| 3D truss, 180 | 3.8 → 0.0 | 56.9 → 4.9 | 36 300 | 0.13 |
| 3D truss, 360 | 12.6 → 0.0 | 899 → 30 | 158 700 | 0.19 |
| 3D truss, 780 | 103 → 0.1 | 60 131 → 300 | 779 475 | 0.38 |
| assembly chain, 100 bodies | | 4.2 → 5.3 | 5 050 | 1.0 |
| assembly chain, 250 | | 20.0 → 25 | 31 375 | 0.81 |
| assembly chain, 500 | | 73.2 → 94 | 125 250 | 0.75 |

`infer` on the 2D chain: each rectangle is held by a point at its corner, and
a point alone took the size of the drawing for how near it is to another. At
100 rectangles the drawing is 400 long and its hundredth a rectangle's width,
so every two corner points next to each other were nearly in one place: 99
candidates that do not hold, a solve that stalls with them, and a diagnosis of
over 6 000 candidates that throws them out (1.07 s). A point alone now takes
the size of what the sketch already puts in one place with it, as the end of a
line takes the line's. And what the sketch says already in so many words (its
corners joined, its sides level) and what points at one height say of each
other are passed over before the diagnosis: 6 345 candidates came to it, now
555. The truss offers nothing at all, and is no longer solved and diagnosed to
find that out.

`derivatives` on the truss: the shortest coefficients of each parameter take
from the coefficients what its 255 relations of some 680 rows each can, and
conjugate gradients took a few hundred passes over them for each parameter.
That projection is the same for every parameter, `Rᵀ (R Rᵀ)⁻¹ R`, so `R Rᵀ`
is factored once: in full where most relations share rows (the truss), sparse
where few do (the assembly chain, where full solves took five times as long as
conjugate gradients). The numbers move by rounding only: of the 158 700 of the
360-parameter truss, none more than 1.6e-11 (the largest is 71); the 2D chain's
and the assembly chain's are the same to the last bit.

Every parameter of a chain follows every dimension before it, so the
derivatives grow with the square of its size: what they cost is near-linear in
how many there are, not in the parameters.

### Advice on large models, again (2026-12-17)

`advise` on the 2D chain of 1800 parameters took 1 053 ms in the table above,
against 24 ms at 792 (C-26). The conflict search was not the cause.

The steps were timed one by one with the public API. Each step does what
`value_that_mends` does for one member of the conflict:

1. Solve without the member.
2. Measure the member.
3. Set it to what it measures.
4. Look for conflicts again.

The fourth step was the slow one. It started from where the host had the
sketch, with the first bottom still 4 long. The member just set to 123 was
then a jump that the solve walks, while the other length already said 123,
so every step of that walk was a contradiction. On this chain the first such
step stalls for 0.83 s.

The check now starts where the sketch solved without the member. There
every other constraint holds, and so does the member at its new value.

Release build, this machine, one run each, ms. The conflict is a second
length on the first bottom: 123 as in the table above, or 5, just off the 4
it has. The "before" column is `5ad801d`:

| `advise` | before, length 123 | after, length 123 | after, length 5 |
|---|---:|---:|---:|
| 2D chain, 198 parameters | 5.7 | 4.5 | 4.5 |
| 2D chain, 792 | 24 | 16 | 55 |
| 2D chain, 1260 | 37 | 23 | 28 |
| 2D chain, 1530 | 49 | 28 | 28 |
| 2D chain, 1800 | 602 | 34 | 35 |

With length 5 at 792 parameters, most of the time is `diagnose`, 40–45 ms.
It solves the conflicting component first, and that component stalls (see
ROADMAP, "Sparse linear algebra"). `conflicts` costs 15 ms at 1800
parameters.

The braced truss and the assembly chain, solved and without a conflict as in
the table above, now take:

| | `conflicts` | `advise` |
|---|---:|---:|
| 3D truss, 780 | 24–31 | 164–196 |
| assembly chain, 500 bodies | 11–14 | 33–41 |

`status` is 125 ms of the truss's advice. `advise` calls it, since C-24, to
leave out the redundant ties that are dependent only where the geometry
stands.

## gcs and ezpz on the same problems (2026-12-16)

`tools/vs-ezpz` (run by hand, not in the workspace or the package) builds
every case of the 2D corpus's solver-neutral export
(`tests/corpus/planegcs_export.json`) that ezpz 0.2.29 can say (points,
lines, circles, arcs; the constraints it maps) for both solvers from the same
numbers, and solves each with its own defaults, then with ezpz held to gcs's
tolerance and iterations (1e-10, 100; its own are 1e-8, 35). Cold solve,
median of five; this machine, gcs at `ed2715f`.

320 of the 514 cases are built for both (the rest have ellipses, splines,
variables, contacts or constraints ezpz has no word for). Every redundant,
singular, well- and under-defined case (300) both solve; of 20 conflicts both
fail 17, and ezpz calls the other three (a line parallel and perpendicular to
another) satisfied, with four `Degenerate` warnings: it meets them by giving a
line no length, which gcs does not count as a solve. Which of their numbers are
left free after the solve is the same in every case both were asked about.

| ezpz / gcs, per case | ezpz defaults | ezpz at gcs's tolerance |
|---|---:|---:|
| geometric mean | 0.69 | 0.72 |
| median | 0.72 | 0.76 |
| range | 0.31–3.47 | 0.37–4.34 |

Summed over the cases both solved, in ms (at gcs's tolerance): rectangles
(120) 31.7 against 23.9, margins (90) 1.46 against 0.66, tangencies (30) 0.28
against 0.30, the rest within a few hundredths. A grid of n × n points, a
distance along every edge (one component), ms:

| Parameters | gcs | ezpz, defaults | ezpz, gcs's tolerance |
|---:|---:|---:|---:|
| 200 | 0.86 | 0.85 | 0.94 |
| 800 | 5.30 | 3.93 | 5.45 |
| 1800 | 16.7 | 12.8 | 19.4 |
| 3200 | 41.4 | 25.8 | 40.5 |
| 5000 | 150 | 105 | 148 |

So at one tolerance the two are level on the large coupled component, and
ezpz spends about a quarter less on the small cases (its overhead per solve).
The absolute times of this run are above the standalone grid probe's (90–99 ms
for 5000 parameters run beside it): the process had solved the corpus first;
both solvers ran in it, one after the other, case by case.

### Again, with what the corpus holds held (2026-12-18)

The export did not say which parameters a case holds (`fix_entity`,
`fix_param`: 55 calls in the corpus), so a held line or circle was free in
both solvers above, and some cases were other problems than the corpus's. It
does now (`fixed`, per entity), and `tools/vs-ezpz` holds them in both (ezpz
by a `Fixed` of each number; an arc held only in part has no such numbers and
is left out, 4 cases). Run again on the 558 cases, gcs at `035a57a`:

- The same 320 are built for both. All 300 that can be solved, both solve.
  **Of the 20 conflicts both fail every one**: the three ezpz "satisfied"
  above gave a zero length to a line the corpus holds, which the export had
  let go. Which numbers are left free after the solve is the same in every
  case.
- Per case, ezpz / gcs: geometric mean 0.65 (median 0.70, 0.32–4.62) at
  ezpz's defaults, 0.66 (median 0.71) at gcs's tolerance. Rectangles (120)
  sum to 26.7 ms against 19.2.
- The grid, ms (gcs since the quotient-graph order and the supernodes,
  C-02):

| Parameters | gcs | ezpz, defaults | gcs | ezpz, gcs's tolerance |
|---:|---:|---:|---:|---:|
| 200 | 0.78 | 0.65 | 0.63 | 0.81 |
| 800 | 3.10 | 3.24 | 2.69 | 4.56 |
| 1800 | 7.00 | 9.66 | 9.03 | 18.2 |
| 3200 | 16.2 | 22.5 | 14.0 | 28.2 |
| 5000 | 63.8 | 93.5 | 54.0 | 128 |

(Each pair of columns is one run; the two runs were one after the other.)

## gcs and planegcs on the same problems (2026-12-18)

`tools/vs-planegcs/compare.py` (run by hand, not in the workspace or the
package; planegcs is LGPL) puts every case of the export that planegcs can
be given to planegcs 0.9.6 (the PyPI build of FreeCAD's solver, native on
this machine) and the same case, from its own document, to gcs at
`035a57a` through its Python binding (a release wheel). Each solve is timed
around the call alone, the median of five cold solves. planegcs solves with
DogLeg, its default, and where that does not report success, from the start
again with Levenberg-Marquardt and then BFGS, the chain FreeCAD's sketcher
falls back on. One judge in the tool evaluates every constraint, as gcs
defines it, on what each solver left (to 1e-8 of the drawing's size), so
that "solved" means the same for both whatever each says.

320 of the 558 cases are built for planegcs (points, lines, circles, arcs and
the constraints mapped; the same 320 as for ezpz).

| Expected | Cases | gcs solved | planegcs DogLeg | planegcs, chain | Same solution |
|---|---:|---:|---:|---:|---:|
| solve | 256 | 256 | 256 | 256 | 250 |
| singular | 10 | 10 | 10 | 10 | 10 |
| redundant | 9 | 9 | 9 | 9 | 9 |
| under | 25 | 25 | 25 | 25 | (a continuum) |
| conflict | 20 | 0 | 0 | 0 | — |

- **Where the two end apart** (6 of 256), gcs's solution is the nearer the
  drawing every time. Four are angles: gcs's `Angle` is between the two lines
  as lines, met at θ and θ + π, and comes to the one nearer the drawing (−45°
  for a line drawn at 17° and asked at 135° from another); planegcs's
  `L2LAngle` is from the one direction to the other, and turns the line round
  to 135°. Two are tangent circles in a chain, which planegcs takes to the far
  side of their neighbours.
- **What each says** agrees with the judge, but for three redundant cases (a
  coincidence given twice), where planegcs's DogLeg says `Converged` (not
  `Success`) at a solution; LM fails them and BFGS says success.
- **Diagnosis as drawn.** The same degrees of freedom in every case but the
  conflicts (9 of 20 the same there). Both name a conflict in all 20
  conflicting cases and in no other, and redundancy in all 9 redundant and 10
  singular ones (and 2 conflicts) and no other. In 17 conflicts planegcs names
  exactly one of gcs's least conflicting sets; in 3, more (59 constraints
  named in all, the least sets 56).
- **Drawn off and solved again** (the 256 cases to solve, each parameter not
  held moved by up to the amount either way, twice; back means where its own
  solve from the drawing came out):

| Amount | Starts | gcs solved | gcs back | planegcs solved | planegcs back |
|---:|---:|---:|---:|---:|---:|
| 0.1 | 512 | 512 | 512 | 512 | 512 |
| 1 | 512 | 512 | 510 | 512 | 512 |
| 3 | 512 | 512 | 498 | 512 | 366 |

  At 3, by family, back of the starts: rectangles 240 of 240 against 109 (the
  rest solved with sides pointing the other way, the only other solutions a
  rectangle held at a corner and given its sides has), tangencies 39 and 36 of
  40, angles 18 and 20 of 20, circle chains 3 and 3 of 14, margins and
  symmetries all.

- **Time**, the cases both solved, planegcs / gcs per case: the solve, median
  2.89, geometric mean 7.04 (0.52–246); the diagnosis, median 5.33,
  geometric mean 14.1 (0.83–596). Summed, in ms: rectangles (120) 53.1
  against 5704 to solve and 42.1 against 11 435 to diagnose; margins (90)
  3.58 against 8.22 and 3.31 against 12.0; the other families within a factor
  of three either way. planegcs's algebra is dense (it diagnoses by a dense
  QR, which FreeCAD keeps below a thousand parameters because its sparse QR
  misjudged ranks), and it costs it on the larger components:

| Parameters | gcs solve | planegcs solve | gcs diagnose | planegcs diagnose |
|---:|---:|---:|---:|---:|
| 200 | 1.38 | 47.2 | 0.65 | 15.3 |
| 800 | 5.62 | 3097 | 4.73 | 916 |
| 1800 | 12.6 | 39 418 | 14.1 | 7107 |

(ms, the grid of n × n points; the two at 1800 parameters once, the rest the
median of five. Larger grids were not run: planegcs would take minutes.)

## gcs and OndselSolver on the same assemblies (2026-12-19)

`tools/vs-ondsel` (run by hand, not in the workspace or the package;
OndselSolver is LGPL, and the driver in `tools/vs-ondsel/driver` is built
against its source and run as a program) writes every case of the assembly
corpus (its documents, as `export_benchmark` writes them) that OndselSolver
has joints for as parts, markers and joints. The driver builds each through
OndselSolver's ASMT classes as FreeCAD's assembly workbench does (a grounded
body held by a fixed joint to a marker of the assembly, a unit mass marker on
every part) and solves it with `runPreDrag`, which builds its system from them
and solves, as every solve in FreeCAD does. gcs at `d9f9d8b` solves the same
case from the same poses (`solve_from`). OndselSolver is FreeCAD's fork at
`4be80ee` (2026-09-19), built Release with MSVC 19.44. Each solve is timed
around the call alone, the median of five cold solves, on this machine. One
judge, gcs's residual of the case at the poses each solver left (to 1e-8 of
the assembly's size), says whether each solved it. OndselSolver's own word is
that it threw nothing, which is how FreeCAD tells; the driver also reads which
joints it took equations of out of the solve as redundant, which it does
without saying.

What each constraint becomes: `Coincident` a spherical joint, `Distance` a
sphere–sphere one, `Angle` / `Parallel` / `Perpendicular` an angle,
parallel-axes or perpendicular joint between markers whose Z axes are the
directions, `Concentric` a cylindrical joint, `PointOnPlane` a point-in-plane
one, `Lock` a fixed one, and a `Joint` its kind, with the drives of its
coordinates folded into its first marker (a revolute joint driven in its angle
is a fixed joint; a screw is a cylindrical joint and OndselSolver's screw
relation). 352 of the 373 cases are given to it: not those with gears (8),
mates of faces (8), a screw driven by its turn (3), a limit (1) or a
coordinate driven to two values (1).

| Expected | Cases | gcs solved | OndselSolver solved | It says solved | Of which not | Same solution | It dropped equations | gcs: redundant | gcs: conflict |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| solve | 310 | 310 | 301 | 309 | 8 | 301 | 296 | 292 | 0 |
| redundant | 4 | 4 | 3 | 4 | 1 | 3 | 3 | 4 | 0 |
| under | 15 | 15 | 12 | 15 | 3 | (a continuum) | 8 | 8 | 0 |
| conflict | 23 | 0 | 0 | 23 | 23 | — | 23 | 6 | 23 |

- **Where both solve, the solution is the same** (304 cases to solve or
  redundant).
- **Most of the corpus is redundant as it is drawn.** A body of the pair and
  star families is pinned by three coincident points (nine equations for six
  freedoms), a link of the chain by two and an angle (seven for six): gcs
  finds redundancy in 292 of the 310 cases to solve. OndselSolver takes such
  equations out at the poses it starts from, by a fully pivoted elimination
  (`GESpMatFullPvPosIC`: the rows left when the largest pivot falls under its
  tolerance), then solves the rest. From the corpus's starts that comes out
  right but in 7 cases: in 3 shafts it took out equations of the grounding,
  and the body moved; in a cylindrical joint, two universal ones and a screw
  it took out others. It says solved in all but one of the universal joints
  (`joint-universal-2`, `iterNo > iterMax`).
- **It says solved in all 23 conflicts.** The equations it takes out are
  among those in conflict, and the rest it meets. gcs says conflict in all 23
  (with the least conflicting sets, C-04).
- **A flipped root, 6 cases** (5 to solve, 1 redundant), no equation taken
  out. Each is a joint whose drives are folded in, so a fixed joint between
  two markers, and OndselSolver brought the two markers together turned half
  a turn about Z from each other (checked: the relative turn is
  diag(−1, −1, 1), the origins together). Its fixed joint holds the frames by
  three direction cosines (x_I·y_J, y_I·z_J and z_I·x_J nil), which that turn
  meets too, and it says solved. The corpus starts every body at the
  identity; from near the solution it comes back to it (below).

**Drawn off and solved again**: the 310 cases to solve, from gcs's solution
with each body that is not grounded moved by up to the amount along each axis
and turned by up to as many radians about each, twice, the same starts for
both; back means to gcs's solution.

| Amount | Starts | gcs solved | gcs back | OndselSolver solved | OndselSolver back | It says solved, not | It dropped equations |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.1 | 620 | 620 | 620 | 36 | 36 | 582 | 584 |
| 0.5 | 620 | 620 | 620 | 36 | 36 | 583 | 584 |
| 2 | 620 | 620 | 584 | 7 | 7 | 519 | 587 |

OndselSolver solves the 36 starts of the joint family, where nothing is
redundant, at 0.1 and 0.5, and 7 of them at 2. In the pair, star and chain
families, from poses that do not meet the redundant equations, those it takes
out are not those the rest imply at the solution, and it ends where they are
not met (and the grounding at times not either), saying solved. At 2, back of
the starts, gcs and OndselSolver: chain 4 and 0 of 40 (gcs solved the other
36 at other solutions of the chain), joint 36 and 7 of 36, pair 144 and 0,
star 400 and 0.

**Time**, the cases both solved, summed, ms:

| Family | Cases | gcs | OndselSolver |
|---|---:|---:|---:|
| chain | 20 | 7.62 | 308 |
| joint | 9 | 0.34 | 24.0 |
| pair | 72 | 2.76 | 84.8 |
| redundant | 3 | 0.029 | 2.31 |
| shaft | 5 | 0.070 | 16.7 |
| star | 200 | 48.2 | 118 281 |
| under | 7 | 0.074 | 4.60 |

Per case, OndselSolver / gcs: median 206, geometric mean 241 (11.4–8909).
Most of it is in the star family (up to 40 bodies each pinned to the ground,
three equations redundant each): 118 s against 48 ms. A chain of bodies, each
held to the one before by two coincidences and an angle (one equation
redundant a link), from its solution drawn off by 0.1:

| Bodies | gcs ms | Solved | OndselSolver ms | Solved | Joints it dropped equations of |
|---:|---:|---|---:|---|---:|
| 20 | 0.42 | yes | 134 | no | 21 |
| 50 | 1.97 | yes | 8 339 | no | 51 |
| 100 | 5.00 | yes | 315 161 | yes | 102 |
| 200 | 34.2 | yes | 8 582 163 (2.4 h) | no (`iterNo > iterMax`) | |
| 500 | | | not back after 10 h, stopped | | |

(100 bodies: OndselSolver once. 200 and 500: a run of one solve each, the day
before, with the harness then.) Doubling the chain multiplies OndselSolver's
time by 38 (50 to 100) and 27 (100 to 200). That was not profiled.

## gcs and SolveSpace on the same problems (2026-12-23)

`tools/vs-solvespace/compare.py` (run by hand, not in the workspace or the
package; SolveSpace is GPL) puts every case of the 2D export that
SolveSpace's library can be given to `slvs` 3.3 (the PyPI build of
SolveSpace's solver, native on this machine) and the same case, from its own
document, to gcs at `ddbd306` through its Python binding (a release wheel).
SolveSpace solves a group at a time with the groups before it held, so what
a case holds goes in group 1 and the rest in group 2; a point held in one
coordinate is held by a vertical or horizontal constraint to a point of
group 1. Each solve is timed around the call alone, the median of five cold
solves (SolveSpace without working out its failed constraints; with them is
its diagnosis). The same judge as for planegcs evaluates every constraint as
gcs defines it on what each left.

270 of the 558 cases are built for SolveSpace. Left out beyond what planegcs
also lacks: a tangency of a line and a circle, or of two circles, that is not
at an end they share (40 cases; SolveSpace's tangency is only that), an angle
with a sign (14; SolveSpace's angle is between directions, either way round:
asked for 30° it settled at −30°), and an arc held in its angle (4).

| Expected | Cases | gcs solved | SolveSpace solved | Same solution |
|---|---:|---:|---:|---:|
| solve | 219 | 219 | 219 | 219 |
| redundant | 9 | 9 | 6 | 6 |
| under | 22 | 22 | 22 | (a continuum) |
| conflict | 20 | 0 | 0 | — |

- **The three redundant cases SolveSpace does not solve** are a coincidence
  given twice: it says `Inconsistent` and leaves the drawing where it was.
- **Diagnosis as drawn.** The same degrees of freedom in every case. Both name
  a conflict in all 20 conflicting cases; SolveSpace also in the three
  doubled coincidences. In every conflict SolveSpace names one constraint (one
  whose removal leaves the rest consistent, 20 named in all), part of one of
  gcs's least conflicting sets (56 constraints in those).
- **Drawn off and solved again** (the 219 cases to solve, by 0.1, 1 and 3,
  twice each): all 438 starts back where each solver's own solve came out, at
  every amount, for both.
- **Time**, the cases both solved, SolveSpace / gcs per case: the solve,
  median 1.85, geometric mean 5.94 (0.79–63); the diagnosis, median 2.41,
  geometric mean 6.95. Summed, in ms: margins (90) 4.8 against 164 to solve,
  rectangles (120) 37 against 56. On one component it cannot split:

| Parameters | gcs solve | SolveSpace solve | gcs diagnose | SolveSpace diagnose |
|---:|---:|---:|---:|---:|
| 200 | 1.87 | 15.8 | 0.97 | 16.5 |
| 800 | 8.21 | 630 | 4.74 | 637 |
| 1800 | 21.4 | 7730 | 18.6 | 7905 |
| 3200 | 34.3 | refused | 44.3 | refused |
| 5000 | 93.8 | refused | 115 | refused |

(ms, the grid of n × n points; from 1800 parameters once, the rest the median
of five. SolveSpace refuses a group of more than 2048 unknowns as
`TooManyUnknowns`.)

**3D.** The families of the 3D corpus SolveSpace can say all of (points,
lines, held planes; distances, projected distances, a point on or off a plane,
a mirror in one, an angle between lines, a line along a direction): tetra,
angle, line-dir, plane-point and mirror, 60 cases. (Not the rest: SolveSpace
has no spheres, cylinders, cones, tori, splines in 3D, surfaces, ranges,
variables, priorities or workplanes that move.) gcs's distance from a plane is
either side; SolveSpace's is given the side the point is drawn on.

| Expected | Cases | gcs solved | SolveSpace solved | Same solution |
|---|---:|---:|---:|---:|
| solve | 15 | 15 | 15 | 15 |
| redundant | 15 | 15 | 15 | 15 |
| under | 15 | 15 | 15 | (a continuum) |
| conflict | 15 | 0 | 0 | — |

The same degrees of freedom in all 60; both name every conflict and every
redundancy. Drawn off by 0.1, 1 and 3, all 30 starts at each back, for both.
The solve, SolveSpace / gcs per case: median 2.43, geometric mean 2.45. A
chain of tetrahedra (each point held by its distances to the three before
it, the first three held), in ms:

| Parameters | gcs solve | SolveSpace solve |
|---:|---:|---:|
| 51 | 0.09 | 0.38 |
| 231 | 0.37 | 4.84 |
| 771 | 1.14 | 81.4 |
| 2091 | 3.34 | refused |
| 2991 | 5.05 | refused |

## Assemblies people made: AutoMate (2026-12-19)

Every corpus above is made by gcs's own code. `cargo xtask corpus` (C-47;
`xtask/`, a workspace of its own, not in the package) fetches public corpora
of models people made in a CAD system, checks them against the sizes and
SHA-256 sums pinned in `xtask/sources.toml`, converts them into gcs documents
and measures gcs on them; the data stays outside the repository. The first is
AutoMate (Jones et al., 2021; Zenodo record 7776208, CC0): 255 211
assemblies of public Onshape documents, each its part occurrences at the poses
Onshape solved them to, and its mates between them at two mate connector
frames.

`corpus convert automate` (`xtask/src/automate.rs`) makes each a gcs
assembly: a fastened mate a `Lock`; revolute, slider, cylindrical, planar and
ball that `Joint`; a pin slot a planar joint from the second frame with its Y
driven to nothing; parallel `Parallel` of the two Z axes; a fixed occurrence
`Fixed` where it is; a mate group `Lock`s. What Onshape's mate dialog adds and
the frames do not carry (the primary axis flipped, the secondary axis turned
by quarter turns, an offset along Z) is read back from the poses, within what
that option can do and only for a mate it does something to: 6 010 fastened
mates had an offset, 2 258 quarter turns, 538 a flip; 3 312 revolute and
3 039 planar an offset; 933 more of the others. 244 117 assemblies
are converted (8 478 318 bodies, 5 034 563 constraints). The 11 094 that are
not have a mate relation (gear 10 189, rack and pinion 4 219, screw 3 176,
linear 824, counted by relation) or a mate that names no two occurrences
(1 785), or (2) an occurrence that is no rigid motion.

`corpus report automate` measures gcs at `ce57bba` on all of them, twelve at a
time on this machine (24 threads), in 35 minutes. Each case: the residual at
the poses as stored, of all its constraints and of each alone; the diagnosis
there; solved again from those poses drawn off (each body that is not fixed
moved by up to 0.01 or 0.1 of the assembly's size and turned by as many
radians about each axis), counted as solved where the residual comes to 1e-9
of the size, or to the solver's tolerance (1e-10) where that is more, and
called off after 10 s.

| As stored, residual / size | Assemblies |
|---|---:|
| ≤ 1e-12 | 238 355 |
| 1e-12 to 1e-9 | 1 130 |
| 1e-9 to 1e-6 | 1 842 |
| 1e-6 to 1e-3 | 573 |
| > 1e-3 | 2 217 |

| Each constraint alone, as stored | Constraints | Met to 1e-9 of the size | To 1e-6 |
|---|---:|---:|---:|
| `Lock` | 3 471 868 | 3 466 435 (99.84%) | 3 467 514 |
| planar `Joint` | 606 200 | 605 401 (99.87%) | 605 432 |
| revolute | 309 423 | 305 929 (98.87%) | 308 121 |
| `Fixed` | 238 556 | 238 556 | 238 556 |
| cylindrical | 172 109 | 170 418 (99.02%) | 171 071 |
| prismatic | 167 476 | 166 848 (99.62%) | 167 014 |
| `Parallel` | 46 246 | 46 096 (99.68%) | 46 100 |
| ball | 16 711 | 16 658 (99.68%) | 16 669 |
| `Drive` (pin slots) | 5 974 | 5 908 (98.90%) | 5 912 |
| all | 5 034 563 | 5 022 249 (99.76%) | 5 026 389 |

- **The mates are read as Onshape meant them.** Where one is not met at the
  poses as stored, the data has it so. In the worst ones looked at, the two
  frames are off by whole quarter turns (90° between the Z axes, 120° about a
  diagonal), which no option of the dialog makes; in one
  (`0208a975…_d79a0d41…`) a fastened mate names occurrences 9 and 4 with the
  frames of another that names 11 and 4. Onshape shows such a mate in error
  and leaves the parts where they were. Others are off by less than a
  millimetre (a cylindrical joint 0.4 mm to the side).
- **A fifth of the pin slots were read wrong at first** (80.3% met): the slot
  is along the X axis of the second frame, not the first (in each pin slot
  not met that was looked at, the offset of the second frame in the first is
  along the second's X axis). Taken from the second frame, 98.9%.
- **Diagnosis as stored**: a conflict in 2 445 (1.0%), all but 38 among
  those not met as stored; redundancy in 53 872 (22%); nothing left free in 23 427.
- **Solved again.** Of the 239 447 met as stored (to 1e-9 of the size) with
  no conflict, 239 088 solve from 0.01 off (99.85%) and 239 081 from 0.1. Of
  those with nothing left free, 23 307 of 23 427 come back where they were.
  359 do not solve from 0.01 off (332 since C-70, 6 since C-64: both below);
  the smallest has four bodies. (At first 12
  of two bodies were counted as not solved: in an assembly of a few
  millimetres 1e-9 of the size is under the solver's tolerance, which they had
  met.)
- **Time**, each case on one thread with eleven others busy: the solve from
  0.01 off, median 0.120 ms, 90% 3.3 ms, 99% 27.5 ms; the diagnosis, median
  0.079 ms, 90% 2.3 ms, 99% 17.5 ms.
- **But a stop is not kept**: a solve given 10 s (`Stop::after`) ran 115 s
  (1 313 bodies; the five slowest, of 1 285 to 1 313 bodies, all ran 110 s or
  more), 123 solves from 0.01 off and 143 from 0.1 were called off, the
  slowest diagnosis took 375 s, and 139 cases kept a thread for more than a
  minute. Iterations of a few hundred bodies take milliseconds each (a
  556-body assembly met as stored, 250 iterations from 0.1 off in 2.1 s,
  unsolved). (Kept since: C-65, below.)

`corpus sample automate 40` writes 40 of them (2 to 60 bodies and at least
one constraint, met as stored, no conflict; one from each of the 40 commonest
mixes of constraint kinds, of 324) into `tests/real_assemblies/manifest.json`
with their diagnosis (175 KB: 426 bodies, 486 constraints, 3 with nothing
left free, 21 redundant), and `tests/real_assemblies.rs` holds gcs to it: met
as stored, the same freedoms and redundancy and no conflict, solved again
from 0.01 off and back where nothing is free.

## Sketches people made: SketchGraphs (2026-12-19)

The second source of `cargo xtask corpus`: SketchGraphs' test split (Seff
et al., 2020), shards 125 to 128, the raw JSON of 505 382 sketch features of
public Onshape documents (Onshape's terms: used here, not passed on).
`corpus convert sketchgraphs` (`xtask/src/onshape.rs`) makes each a gcs
sketch: points, segments, circles and arcs at the geometry Onshape solved them
to; each constraint its gcs counterpart (the module's docs have the table);
what is projected, intersected, pierced or silhouetted from the model held
where it is, and what a constraint on geometry outside the sketch is on
held where it is too (the data has not that geometry: such a sketch has
fewer freedoms than it had in Onshape). A dimension's value is its
expression where that is a number and a unit (1 043 982 of them), else what
the geometry measures (197 249).

364 774 sketches are converted (3 062 205 entities, 6 143 177 constraints),
57 124 have no constraint, and 83 484 are left out, by the first thing in
each that is not converted: an offset (17 686), a circular pattern (15 741)
or a linear one (6 621); a constraint on an ellipse, a spline, a conic, text
or an image (30 883 in all); a centre line dimension (3 133); a line of no
length (a fillet or a trim leaves one; Onshape keeps its direction, which a
line of gcs, from its ends, has not) or a circle of no radius (5 379);
a distance to the far side of a circle (1 472). Of the 11 299 912 constraints
of all the sketches, 95.1% are converted.

**The vocabulary (P6).** Whether gcs has what each constraint asks for,
converted here or not, is counted apart (`vocabulary` in the converter): of
the 11 239 420 that are not reference dimensions, 11 179 388 (99.47%). The
60 032 it has not: on text or an image 41 777; on an Onshape conic (its rho,
a point or a tangent on one) 8 737; between two splines 4 530; to the far
side of a circle 2 251 (Onshape measures a distance to either side of a
circle; gcs's are to the near side or the centre); references to nothing in
the sketch 2 579; a centre line dimension of a circle 158. Without text and
images, 99.86%. P6 asked for 99%.

`corpus report sketchgraphs` measures gcs at `6a4e88d` on all of them,
twelve at a time on this machine, in 8 minutes, as for AutoMate (each number
of a sketch that is not held drawn off by up to 0.01 or 0.1 of its size).

| As stored, residual / size | Sketches |
|---|---:|
| ≤ 1e-12 | 361 720 |
| 1e-12 to 1e-9 | 412 |
| 1e-9 to 1e-6 | 346 |
| 1e-6 to 1e-3 | 381 |
| > 1e-3 | 1 915 |

| Each constraint alone, as stored | Constraints | Met to 1e-9 of the size |
|---|---:|---:|
| `Coincident` | 2 212 243 | 2 208 792 (99.84%) |
| `Parallel` | 638 869 | 638 830 (99.99%) |
| `Symmetric` | 395 603 | 394 319 (99.68%) |
| `Horizontal` | 366 685 | 366 578 (99.97%) |
| `Perpendicular` | 301 503 | 301 482 (99.99%) |
| `LineLength` | 300 626 | 300 433 (99.94%) |
| `PointOnLine` | 289 395 | 289 158 (99.92%) |
| `Diameter` | 205 515 | 205 449 (99.97%) |
| `PointLineDistance` | 202 111 | 201 931 (99.91%) |
| `Vertical` | 171 609 | 171 527 (99.95%) |
| `Tangent` (a line and a circle) | 140 441 | 140 382 (99.96%) |
| 20 other kinds | 918 577 | 917 627 (99.90%) |
| all | 6 143 177 | 6 136 508 (99.89%) |

- **The constraints are read as Onshape meant them.** Three readings were
  wrong at first, and the as-stored check found each: a line Onshape has cut
  down to nothing still has its direction there, and a tangency to it was
  not met (2.6% of the line–circle tangencies); a distance to a circle was
  read as one to the near side, where Onshape measures to either (`halfSpace`)
  — one inside the other is the near side too, and only a far side is not in
  gcs's vocabulary (circle–circle distances 89.4% met, line–circle 85.0%,
  now all but 2 and 0); the ends a projection names (`USE_END`, a point of a
  projected edge) were looked up as entities, which left 341 064
  projections unconverted. What is still not met is in sketches Onshape did not solve
  either: in the ones looked at, two points a coincidence names 25 mm apart
  in the data; the symmetric ones not met are a few to a sketch.
- **Diagnosis as stored**: a conflict in 2 068 (0.57%); redundancy in
  182 784 (50%); nothing left free in 253 785 (70%, more than in Onshape:
  what is tied to geometry outside is held).
- **Solved again.** Of the 361 537 met as stored with no conflict, 360 627
  solve from 0.01 off (99.75%) and 356 348 from 0.1 (98.56%); of those with
  nothing left free, 251 832 of 253 785 come back. The 910 that do not solve
  from 0.01 off have 22 entities at the median. Their 1 820 solves (both
  amounts), counted in a build that says so: 1 263 collapsed geometry and
  were made again by damped steps (C-66), and 982 of those collapsed it
  again, 169 ran out of iterations (C-67; 400 and 3 967 since, below; 383
  from 0.01 off since C-70, 326 since C-64). (Before lines of no length and
  circles of no radius were left out, 3 735 did not solve: drawn off, such a
  piece has a size, and the solve that takes it back to none is refused as a
  collapse.)
- **Time**: the solve from 0.01 off, median 0.048 ms, 90% 0.29 ms, 99%
  4.3 ms; the diagnosis, median 0.030 ms, 99% 2.4 ms.
- **And a stop is not kept in 2D either** (C-65): a solve given 10 s ran
  204 s (1 028 entities), 41 from 0.01 off and 111 from 0.1 were called
  off, and the slowest diagnosis took 389 s. (Kept since: C-65, below.)

## Sketches people made, solved again: what collapsed (C-67, 2026-12-20)

Of SketchGraphs' sketches met as stored with no conflict (above), 910 did not
solve again from 0.01 of their size off and 5 189 from 0.1, most of them
refused for collapsing geometry. `corpus report` now says why each one did
not (`why_not` in `xtask/src/report.rs`): it solves the stored sketch from
where it is (does gcs take it as met?), and the start again keeping the last
iterate, to see what came to nothing (a length or radius under 1e-6 of the
size where the solve stopped, not at the start), and whether that piece is
no longer than a start drawn off by the amount can change a length by
(2·√2 times the amount, of the size).

Two things were found in the 910, one by one:

- **Blocks.** A half disc with a radius line from its centre to the top of
  its arc: the line's end is on the circle by a point-on-circle and again by
  being where the arc ends, a redundancy that the numbers show and the
  layout of the equations does not. Solved block by block (each block from
  where it stands, in turn), the blocks settled the arc's ends first and left
  the vertical diameter one equation, `r·(cos a₁ − cos a₀) = 0`, whose only
  root, the angles now set apart, is a radius of nothing. The damped solve
  made again after a collapse (C-66) went block by block too, and collapsed
  the same way. Made again whole, the half disc keeps its radius.
- **Starts off by more than a piece is long.** A free side of a small
  rectangle, from a start off by more than it is long, comes to nothing as
  readily as to any length. Made once more with what collapsed held at the
  length (or radius) it started with, it is solved as drawn where that size
  is free; where the rest decides it the hold does not converge, and the
  failure stands.

On the 910, the solve made again whole by damped steps solved 406, the
dogleg instead of damped steps 344; with the holds as well, 512. gcs with
both, against `58c16cb` (the classes in one build of the report; the run
before the fix shared the machine with a build, so its "called off" may be a
few high):

| Not solved again, why | 0.01 before | 0.01 after | 0.1 before | 0.1 after |
|---|---:|---:|---:|---:|
| a line or circle came to nothing, longer than the start is off | 392 | 9 | 313 | 48 |
| a line or circle came to nothing, no longer than that | 314 | 189 | 3 764 | 2 762 |
| stalled | 80 | 88 | 666 | 721 |
| ran out of iterations | 48 | 48 | 298 | 297 |
| called off at 10 s (C-65) | 31 | 29 | 103 | 102 |
| not met to gcs's tolerance as stored | 33 | 24 | 30 | 22 |
| `ConvergedToPrecision`, not to 1e-9 of the size | 8 | 8 | 3 | 3 |
| `BranchFlip` | 5 | 5 | 12 | 12 |
| all | 911 | 400 | 5 189 | 3 967 |

Of the stalls after, 46 (0.01) and 197 (0.1) stopped within 1e-9 of the
size, short of gcs's own tolerance, which is of each equation's unit: two
held points and a length between them that disagree by 1e-10 m, met as
stored to 1e-9 of the size and not to gcs's 1e-10 (so too the "not met as
stored", which do not converge from where they were stored either). Of
those that ran out of iterations, 6 and 6 stopped so.

So, from 0.01 off, 361 137 of the 361 537 solve (99.89%, from 99.75%), and
the collapses the starts do not explain went from 392 to 9; from 0.1 off,
357 570 (98.90%, from 98.56%), 313 to 48. What is left from 0.1 is mostly
pieces no longer than the start is off: a start drawn off by a tenth of the
sketch's size can turn round a side shorter than 0.28 of it, and says
nothing of which way it went. Those with nothing left free come back as
before from 0.01 (251 832 of 253 785) and a few more from 0.1 (247 493,
from 247 400). The time of a solve did not change (median 0.047 ms, 99%
4.4 ms); the solves made again run only after a collapse.

## A stop kept, in long steps and in a diagnosis (C-65, 2026-12-20)

A solve given 10 s ran 115 s on AutoMate and 204 s on SketchGraphs, and a
diagnosis, which nothing stopped, 375 s and 389 s (above). Timed piece by
piece on the slowest of each (with temporary probes, one case on one thread):

- **A solve: one step.** The Gauss–Newton step of a large system is taken by
  conjugate gradients preconditioned by a sparse factor (`sparse_step`);
  where those do not get there, by the dense factorisations: the normal
  equations' LU and then the shortest step by a pivoted QR, whose cost goes
  with the rows times the square of the columns. One such step took 76 s of
  a 2D solve of 3 071 columns and 6 623 equations (1 028 entities), and 17 s
  of an assembly of 2 370 columns (1 297 bodies); every other iteration took
  0.1–0.27 s and 70 ms, the conjugate gradients (up to a third as many steps
  as there are columns). The stop was looked at between iterations only.
  Twelve at a time on this machine the dense steps run several times slower
  (memory), hence 115 s and more in the reports. The settling solve of a
  2D diagnosis (876 entities) was stuck in the same step, 17 s.
- **An assembly's diagnosis: the relations.** Of 2 496 bodies, 17 745
  constraints, 106 469 rows: the elimination took 0.2 s, and working out
  what each of the 91 500 rows that depend on others is of the rest 43 s,
  each going back over all 14 969 kept rows with a vector of all the rows;
  the check of each relation, a vector of all the columns each, 3 s more.

What changed: the solve's own stop is seen inside its long steps
(`Stop::watched`; the dense QR and LU look at it every column, the conjugate
gradients every step, and the dense ones are not begun once it has come);
the diagnosis looks at it as it eliminates, relates and checks its rows;
the relations go back over only the kept rows that took from a row they are
made of so far (to the bit as before), and the checks share one vector.

| The slowest, of a solve given 10 s | Before | After |
|---|---:|---:|
| AutoMate, solve from 0.01 off | 115 s | 10.2 s |
| AutoMate, diagnosis | 375 s | 10.1 s (9 called off) |
| SketchGraphs, solve from 0.01 off | 204 s | 10.4 s |
| SketchGraphs, diagnosis | 389 s | 10.1 s (6 called off) |
| the assembly of 2 496 bodies, diagnosis, alone | 46.7 s | 1.25 s |
| `corpus report automate`, all of it | 35 min | 6.3 min |
| `corpus report sketchgraphs`, all of it | 9.2 min | 6.3 min |

(The report now gives a diagnosis 10 s too, and does not solve again a case
whose diagnosis was called off: 9 of AutoMate's, 6 of SketchGraphs'.) What is
solved again is as before, but for fewer called off: AutoMate 115 from 0.01
off and 135 from 0.1 (123 and 143 before), solved 240 108 and 240 088 (one
more each), the 359 met as stored that do not solve (C-64) the same;
SketchGraphs 32 and 96 called off (39 and 111), 399 met as stored that do
not solve from 0.01 (400). Medians did not move (0.125 ms and 0.043 ms).

Not changed: a large system whose conjugate gradients do not get there
still takes the dense step when it has the time; given ten minutes, the
assembly of 1 297 bodies from 0.01 off did not solve (C-70). (Since: C-70,
below.)

## Steps of large systems whose columns are far apart (C-70, 2026-12-20)

Given no time, a large solve could still take a dense step of seconds to a
minute where its conjugate gradients did not get there (above): the assembly
of 1 297 bodies (2 370 columns) from 0.01 off was not solved in ten minutes.
Taken apart with temporary probes, that assembly alone:

- **The steps fell short.** Every iteration's conjugate gradients took all
  the 782 steps they are allowed and ended on the measure of what is left
  (through the preconditioner) at 1e-10 to 1e-12 of where it began, going up
  and down from about the thirty-second step on; three times in 18
  iterations not even that, and the dense step followed, 17–20 s each.
  Against the dense step at the same iterate, the conjugate gradients' step
  left 196 of the linear model's 1.1e11 (squared), the dense one 1e-7, and
  the two differed by half their length. The solve went down three or four
  times over a step (residual 8 295, 2 294, 903, 435, ...); with dense steps
  only, it squares what is left (8 295, 57, 0.039, 1.6e-4, 2.6e-8), 25 s a
  step.
- **Why: the columns.** The squares of the columns of that component span
  thirteen decades: 365 of the 2 370 are about 1e-13 of the largest, 1 042
  about 1e-10 (the turns of bodies whose mates are near their middles,
  against those of bodies with many mates far off). The ridge added to
  `JᵀJ` for its factor, 1e-10 of the largest, was as much as those columns
  or a thousand times more: the preconditioner left them out, and so did the
  measure the steps end on. A 2D sketch of 3 071 columns spans eleven.

The ridge, the same for all columns, on `corpus report automate` (dense
steps of 64 columns or more counted by a probe, their time summed over the
twelve threads):

| Ridge, of the largest | Called off at 10 s, from 0.01 / 0.1 off | Met as stored, not solved again | Dense steps (of 1 000 columns or more) | Their time | Report |
|---|---:|---:|---:|---:|---:|
| 1e-10 (before) | 115 / 135 | 359 | 1 162 (243) | 1 689 s | 395 s |
| 1e-12 | 1 / 1 | 333 | 884 (11) | 40 s | 163 s |
| 1e-13 | 2 / 1 | 332 | 1 016 (8) | 36 s | 160 s |
| 1e-14 | 1 / 2 | 332 | 858 (10) | 37 s | 152 s |
| 1e-15 | 0 / 0 | 332 | 851 (12) | 12 s | 135 s |
| 1e-16 | 6 / 9 | 337 | 1 812 (17) | 183 s | 374 s |

At 1e-16 the rounding of the factor is near the ridge. But so small a ridge
for every system undoes what the steps are for where a direction is held by
nothing: the factor's rounding there is more than the ridge, the steps go
along it, and in the unit tests the shortest step of an under-constrained
system was off by 0.24% (it is to be within 1e-6) and a direction held only
by a rounding was stepped along. So the ridge is 1e-10 of the largest
column as before, unless that is more than a hundredth of the smallest, and
then a hundredth of the smallest, but not less than 1e-14 of the largest: a
system the squares of whose columns are within eight decades of each other
has the same steps, to the bit.

And past 1 000 columns, where the conjugate gradients run out, the step is
where they got to, not a dense one: that takes a third of a second at 1 074
columns, 6 s at 2 094 and 10 s (called off) at 2 886, twelve at a time.
(That alone, on top of a ridge of 1e-14: called off 1 / 2 to 0 / 1, the
rest the same; on SketchGraphs 13 / 30 to 11 / 26, 384 not solved again to
382.) Keeping the best of their steps rather than the last was tried as
well: nothing more solved, and slower (median 0.147 ms, against 0.131), not
kept.

| | Before | After |
|---|---:|---:|
| AutoMate, called off at 10 s, from 0.01 / 0.1 off | 115 / 135 | 1 / 0 |
| AutoMate, solved again, 0.01 / 0.1 | 240 108 / 240 088 | 240 223 / 240 205 |
| AutoMate, met as stored, no conflict, not solved from 0.01 off | 359 | 332 |
| AutoMate, a solve from 0.01 off, median / 99% | 0.139 / 25.6 ms | 0.128 / 24.1 ms |
| AutoMate, the report | 395 s | 185 s |
| SketchGraphs, called off, from 0.01 / 0.1 off | 32 / 95 | 15 / 27 |
| SketchGraphs, solved again, 0.01 / 0.1 | 362 767 / 359 135 | 362 783 / 359 141 |
| SketchGraphs, met as stored, no conflict, not solved from 0.01 off | 399 | 383 |
| SketchGraphs, a solve from 0.01 off, median / 99% | 0.045 / 4.05 ms | 0.044 / 4.29 ms |
| SketchGraphs, the report | 378 s | 245 s |

(Before is `a76f547`, run again today. Diagnoses called off at 10 s, whose
cases are not solved again: 10 and 6 before, 2 and 2 after.) Alone, on one
thread: the assembly of 1 297 bodies from 0.01 off solves in 87 ms (424
iterations, its small components counted), and from 0.1 off fails in
0.28 s after 678 (C-64), where it was called off; the sketch of 1 028
entities (3 071 columns) ends in 3.3 s, a branch flip, where it was called
off after 200 s.

Left: of the sketches still called off (15 and 27), the slowest are large,
227 to 1 437 entities, and their trust region closes in step by step without
a dense step: on the one of 1 028 entities the radius went from 52 to 0.003
in 20 iterations and the residual down by 10–40% a step, the same with a
ridge of 1e-10 or 1e-14 (C-69). The slowest assembly solves are of 4 828–4 920 bodies, 6–10 s.

## Redundant constraints that disagree a little (C-64, 2026-12-20)

Of AutoMate's assemblies met as stored (to 1e-9 of the size) with no
conflict, 332 did not solve again from 0.01 off (above). Taken one by one
with a probe that draws them off as the report does:

- **They are not met to gcs's tolerance as stored.** Solved from the poses
  they were stored in, 322 stall and 5 run out of iterations; from 0.01 off,
  the last iterate of 327 comes to within twice the residual they were
  stored with. Their redundant mates disagree there: in the smallest, of
  four bodies, two cylindrical joints between the same two parts have axes
  9e-10 m apart; 210 of them are copies of two assemblies of 1 254 and
  1 266 bodies, 3 m across, whose equations are left at about 2e-8 m. Per
  equation, in its unit, what is left at the stall is 1e-10 to 1e-7. The
  diagnosis reads every one of the 332 as partially redundant, with no
  conflict. gcs holds a component smaller than a metre to 1e-10 of its size
  (and a larger one to 1e-10), the report's "met as stored" is 1e-9 of the
  size, and the diagnosis takes a dependent row to agree within 1e-9
  (`CONSIST_TOL`) and to be in the gray band up to 1e-6 (`PARTIAL_TOL`):
  the solve stalled and put the parts back where the diagnosis saw no
  conflict.
- **Of the other five**, four have a part tens to thousands of kilometres
  away (a part a planar mate let slide 83 km, 230 km, 2 766 km): the size of
  the assembly is its alone, and 0.01 of it moves millimetre parts by
  kilometres. Drawn off by 1 mm or 1 m instead, they solve; by 1 km, two
  of the three do not, by 30 km none does.
  The fifth, of 23 bodies, is met as stored to 1e-15 and stalls from 0.01
  off at 5e-10 of the size: 21 locks and two hinges, one lock between two
  parts that the hinges place as well, where the dogleg goes down 1–5% a
  step for 100 steps and the damped steps stop at 2.1e-10 (in units).

So a solve that comes to rest where no step lowers the residual, with
every equation within `PARTIAL_TOL` of its unit, ends there as
`SolveStatus::ConvergedRedundant`, which counts as converged; one where
nothing can move, within `CONSIST_TOL`, as the diagnosis holds it. A dogleg
that runs out of iterations creeping (a part in ten thousand a step) while
the damped steps came to such a rest gives way to them. The precision
allowance far from the origin excuses none of it: a conflict of 0.01 a
billion units out would otherwise pass (`tests/scale.rs`).

On SketchGraphs that first made things worse: from 0.01 off, 383 not solved
became 438, 123 new among them. Their solves came to rest at 1e-8 to 1e-6 of
the size in a block of their component, short of a constraint the others
allow only at an extreme (a line as far from another as a half arc's
diameter, met only where the arc stands upright), where the component whole
meets them all. A block that comes to rest so now counts as not converged
(the component is solved whole, as when a block fails), and the component
over its alias classes that does is solved again whole and the nearer rest
kept: of the 123, 117 come back by the first and 6 by the second, and none
is lost. An assembly's motion still takes the least disagreement for a step
past a limit (it finds a limit by halving the step until the solve fails).
Tried and not kept: a few unregularised steps from such a rest (as after
converging), which would take a rest at an extreme on to a solution: two of
the 123 sketches collapsed, no assembly came nearer.

| | Before | After |
|---|---:|---:|
| AutoMate, met as stored, no conflict, not solved from 0.01 / 0.1 off | 332 / 338 | 6 / 13 |
| AutoMate, solved again, 0.01 / 0.1 | 240 223 / 240 205 | 240 612 / 240 595 |
| AutoMate, a solve from 0.01 off, median / 99% | 0.127 / 21.5 ms | 0.130 / 22.6 ms |
| AutoMate, the report | 171 s | 177 s |
| SketchGraphs, met as stored, no conflict, not solved from 0.01 / 0.1 off | 383 / 3 962 | 326 / 3 828 |
| SketchGraphs, solved again, 0.01 / 0.1 | 362 783 / 359 140 | 362 873 / 359 308 |
| SketchGraphs, not met to gcs's tolerance as stored, 0.01 / 0.1 | 24 / 22 | 0 / 0 |
| SketchGraphs, stalled within 1e-9 of the size, 0.01 / 0.1 | 44 / 203 | 17 / 101 |
| SketchGraphs, a solve from 0.01 off, median / 99% | 0.048 / 4.54 ms | 0.043 / 4.00 ms |
| SketchGraphs, the report | 257 s | 236 s |

(Before is `31cc69b`, run again today; a few of the largest cases are
called off at 10 s or not from run to run, twelve at a time.) The report
now says why an assembly was not solved again, as it does for a sketch: of
AutoMate's 6, four have a part far out and two came to rest as above a
little over the report's 1e-9 of the size. The diagnosis counts eleven
fewer conflicts (2 444 to 2 433): it solves a cluster that reads as
conflicting, and these now solve.

Left: a rest short of a constraint met only at an extreme counts as
converged where the component whole comes to it too (the assembly of 23
bodies): what is left there falls with the square of how far the geometry
still is, so it can be off by the square root of what is left. And probing
the D above, drawn as a sketch of its own without what Onshape held:
from 300 starts 0.01 off, a D 0.375 m wide (or more) solves from every
one, and 0.0375 m wide from 124, the rest running out of iterations,
whether or not blocks may rest (C-71; since, from all of them: below).

## A drawing smaller than a unit, solved as one a unit across (C-71, 2026-12-20)

The D above, drawn as a sketch of its own with nothing held (a half arc,
two lines from its ends, parallel, as far apart as it is across), from 300
starts drawn off by 0.01 and 0.1 of its width, all of its numbers:

| Width | 0.01 off, before | 0.1 off, before | 0.01 off, after | 0.1 off, after |
|---:|---:|---:|---:|---:|
| 0.0375 | 124 | 14 | 300 | 300 |
| 0.375 | 300 | 300 | 300 | 300 |
| 37.5 | 300 | 300 | 300 | 300 |

Traced at 0.0375 (with temporary probes): five steps bring the residual to
1e-9 of the size, and then the Gauss–Newton step grows longer as it nears
the solution (5e-4 to 1.4e-3, on a drawing of 0.0375), the arc's ends
having to turn toward upright where the distance is met only at its most;
it is rejected, the trust radius is cut to 1.2e-5, and every step after
gains between a quarter and three quarters of what the linear model
promised, so the radius neither grows nor shrinks: a few parts in a
thousand a step, 100 steps, and then the damped steps the same. The radius
and the shortest step are measured in the parameters as they are, and an
arc's ends are angles: at 0.0375 a turn moving an end by a length costs
133 times that length (one over the radius), at 37.5 a 7.5th of it. So
whether a solve gets there depended on the size the drawing was made at.

Below a unit, gcs already measures a component's equations in units of its
size. The parameters along a curve (the ends of arcs of circles, ellipses,
hyperbolas and parabolas, of offsets, a contact's place: numbers of no
unit) are now taken in that unit too, and the most a step may turn one by
with them; every other parameter is a length. A drawing smaller than a
unit is then solved as it is drawn a unit across, step for step (a test
compares a D 0.0375 and one 0.375 across, drawn off alike: the same
iterations, the same shape to 1e-9); one a unit across or larger is solved
as before, to the bit (the generated corpora are of that size and nothing
of them moved).

Tried first and not kept: each such parameter in units of how far the
curve moves the point (an arc's radius). That makes every size the same
too, but it makes a turn of a larger arc dearer than it was: the half disc
of `tests/degenerate.rs` (a radius of 8) solved from 143 of 200 starts 0.1
off instead of 200, and SketchGraphs gained 16 sketches from 0.01 off and
lost 6 from 0.1.

| SketchGraphs, met as stored with no conflict | Before | After |
|---|---:|---:|
| Not solved from 0.01 / 0.1 off | 326 / 3 828 | 310 / 3 696 |
| Of those, run out of iterations | 40 / 287 | 38 / 273 |
| Of those, a line or circle came to nothing | 196 / 2 869 | 184 / 2 756 |
| Solved again, all, 0.01 / 0.1 | 362 873 / 359 308 | 362 889 / 359 444 |
| A solve from 0.01 off, median / 99% | 0.043 / 4.00 ms | 0.044 / 4.03 ms |

(Before is `151eadc`; the diagnosis reads two more sketches as
conflicting, which solves a cluster that does first, so 361 535 are met as
stored with no conflict, two fewer.) From 0.01 off, 13 that solved do not
and 29 that did not do; the 60 whose solve ran out of iterations before
and after it does not help (C-69). AutoMate is not touched (an
assembly has no parameter along a curve).

## What is left from far starts, by cause (C-69, 2026-12-20)

SketchGraphs' sketches met as stored with no conflict that do not solve
again, the line or circle that came to nothing aside (C-67), each made
again with temporary probes from the start the report drew: with 1 and 3
restarts, with 2 000 iterations, once more from where the first stopped,
and diagnosed where it stopped. Before C-69, 127 from 0.01 off and 939 from
0.1 off (those called off at 10 s among them); of them, 20 and 103 had
stopped within 1e-9 of the size and were said to have stalled or to have
run out of iterations.

Those were two faults, not the precision of the data. A solve that takes a
line or circle to nothing is refused, and what collapsed is solved again
from where it started, held at the size it had there if it collapses again
(C-67); the solve looked for what collapsed where it stopped. A failed
solve that put its components back where they started (`Restore`, the
default) had nothing collapsed left to see, so the retry ran only for one
that kept what it came to (`KeepLast`); and there, when the retry met
every constraint, the solve still said the first one had stalled. Now the
core notes where each component it puts back had come to, the sketch looks
for what collapsed there, and the whole is judged as a solve of no
iterations judges it. A self-made fillet's corner (two held lines, a circle
of given radius tangent to both through their held ends, a short line
tangent to it at a given angle, its end on it: `tests/degenerate.rs`)
stalled from 12 of 300 starts 0.3 of its size off, with either policy; 8
now.

| SketchGraphs, met as stored with no conflict | Before | After |
|---|---:|---:|
| Not solved from 0.01 / 0.1 off | 311 / 3 696 | 296 / 3 602 |
| Of those, stopped within 1e-9 of the size | 20 / 103 | 6 / 9 |
| Solved again, all, 0.01 / 0.1 | 362 888 / 359 444 | 362 903 / 359 540 |
| A solve from 0.01 off, median / 99% (the two run back to back) | 0.047 / 4.22 ms | 0.047 / 4.17 ms |

(Before is `61c47ce` with the report's list by cause; a few called off at
10 s come and go with the machine's speed.) Most of those solved again say
`BranchFlip`: a short piece the start had pointing the other way, turned
back.

What is left, after (0.01 / 0.1 off; a restart is brought back if it
meets the constraints, and back where it was stored if every number is
within 1e-6 of the size of it; "singular" is a solution where the
Jacobian has less rank than where the solve stopped, the constraints
depending on each other only there):

| Ended | Cases | 1 restart | 3 restarts | 2 000 iterations | Again from the end | Singular there |
|---|---:|---:|---:|---:|---:|---:|
| Ran out of iterations | 42 / 281 | 14 / 104 | 18 / 154 | 22 / 71 | 9 / 72 | 33 / 155 |
| Stalled | 43 / 518 | 14 / 209 | 20 / 361 | 4 / 5 | 4 / 32 | 4 / 36 |
| Converged, above 1e-9 of the size | 16 / 22 | | | | | |
| Called off at 10 s | 11 / 28 | | | | | |

- **Stalled**: no step lowers what is left, and that is seldom where the
  constraints come to depend on each other (where the solve stopped the
  Jacobian has less rank than at the solution for 2 / 51). A start a tenth
  of the size off says little of where a piece much shorter than that goes
  (as with what collapses), and the solve ends in a valley of the residual
  that is not a solution. Restarts find one, but often not the one drawn:
  of the sketches with nothing left free that three restarts solved, 6 of
  18 from 0.01 off and 199 of 300 from 0.1 off came back where they were
  stored. So restarts stay asked for, not done unasked.
- **Ran out of iterations**: mostly a crawl to a solution where the
  constraints depend on each other only there, as a line tangent to a
  circle with its end on it does (33 of 42 from 0.01 off). Traced on one:
  within 1e-5 of the solution the Gauss–Newton step is forty times longer
  than any that lowers the residual (it gains −27 times what the linear
  model promised), the trust radius is halved and then tripled in turn,
  and the residual falls by a tenth a step, to 1e-8 of the size after 100;
  the damped steps from the start crawl too. 2 000 iterations bring 22 of
  42 back. That is C-72.
- **Converged, above 1e-9 of the size**: gcs says these converged (to the
  precision of their numbers, at a redundant rest, or turned over), with
  up to 1.5e-6 of the size left: constraints on the direction of a line
  whose length the drawing makes very short, which their numbers resolve
  only that far. The report asks 1e-9 of the size of every sketch; gcs's
  tolerance is of each equation in its own unit and stays so.
- **Called off**: the large sketches whose trust region closes in step by
  step (C-70).

The 15 and 94 sketches the two faults gave back are what C-69 solved; the
rest is the valleys a far start falls into, which only another start gets
out of, and C-72.

## Solves that crawl to where a gap closes (C-72, 2026-12-20)

Of SketchGraphs' sketches met as stored with no conflict, 42 ran out of
iterations from starts 0.01 of their size off (C-69). Traced with temporary
probes, most do not crawl to a double root, where a Gauss–Newton step halves
what is left and is taken whole; they crawl to where an equation has no
slope: a cone. A distance of nothing between two points (`|p1 − p2| − 0`;
Onshape lets one be drawn, and a sketch of four hexagons pins each centre so,
twice over), two circles that a distance holds concentric, the direction of
a line a thousandth of the drawing long. At a distance `e` from the cone's
tip, a step `h` across it costs `h²/(2e)` that the linear model does not
see: the step the dogleg can take shrinks with what is left, and what is
left falls by a tenth a step. On the hexagons, the Gauss–Newton step was
twenty times longer than any that lowered the residual; on another, forty.

| Tried (temporary, on the 42; solved by the default solve) | Solved |
|---|---:|
| As it was | 0 |
| A pass whose residual still halves in 20 iterations goes on (up to 3 to 20 times as many) | 8 |
| The same while it falls by a twentieth in 20 (up to 20 times) | 15 |
| 200 / 300 / 500 / 1 000 iterations | 11 / 12 / 13 / 18 |
| A second-order correction after a rejected Gauss–Newton step | 0 |
| The same after any rejected step | 1 |
| The trust region in a norm scaled per column (MINPACK's running column norms) | 4 |
| Damped steps from where the dogleg stopped, when it got within 1e-4 of where it began | 5 |
| A distance of nothing written as a coincidence | 10 |
| That and the scaled trust region | 14 |

None of the solver's was kept. The second-order correction is solved with
the same Jacobian that misled the step, and came out longer than the step;
more iterations make a solve that fails cost as many times more. A distance
of nothing is a coincidence said in one equation, which takes two freedoms
(the diagnosis counts one) and which no single equation can say with a
slope; as two equations its number of equations would follow its value,
which a walk to a changed dimension or an expression takes through nothing.
So `cargo xtask corpus` writes Onshape's distance of nothing between points
(or to a circle's centre) as `Coincident`, what it says, and the
documentation of `PointDistance` says what one costs.

| SketchGraphs, met as stored with no conflict | Before | After |
|---|---:|---:|
| Run out of iterations from 0.01 / 0.1 off | 38 / 273 | 29 / 258 |
| Not solved from 0.01 / 0.1 off | 296 / 3 602 | 287 / 3 597 |
| Distances written as coincidences | | 228 |

(Before is C-69's report.) The 33 left from 0.01 off (4 of them within 1e-9
of the size) are the other cones and the other singular solutions: C-72
stays open.

### What runs out of iterations, by where it stops (2026-12-23)

A start drawn off by a share of the whole sketch's size turns over a
piece much shorter than that, and a solve from there that does not come
back is the start's doing, not a crawl. The report now says so: of a
solve that did not come back and in which nothing came to nothing, it
looks at the three constraints least met where the solve stopped (kept,
not put back) and counts it as "at a piece no longer than the start is
off" when one of them is on a line, circle or arc no longer than the start
can turn over (the offset times 2√2); else "within 1e-8 of the size" where
it stopped that near. `XTASK_DETAIL` prints those three constraints.

| SketchGraphs, met as stored with no conflict, run out of iterations | From 0.01 off | From 0.1 off |
|---|---:|---:|
| At a piece no longer than the start is off | 36 | 475 |
| Within 1e-9 of the size | 5 | 4 |
| Within 1e-8 of the size | 2 | 1 |
| Further | 9 | 21 |
| All | 52 | 501 |

Of the 16 from 0.01 off that are not at a short piece, 7 crawl near the
solution; 5 stop between 1e-7 and 1e-5 of the size (a distance to a point on
an arc, a horizontal or a perpendicular line, two arcs a distance keeps
concentric); 6 stop between 1e-3 and 1e-1 (a tangency, two circles a
distance keeps concentric, fixed points of a large sketch).

The damped steps with the damping following the residual instead of
Nielsen's rule alone, `μ` proportional to `‖f‖` (Fan and Yuan) or `‖f‖²`
(Yamashita and Fukushima), which converge fast where the residual bounds the
distance to the solutions (a cone does), on those 16: 14 and 15 left, and
from 0.1 off 30 and 28 of 32. Not kept: a solve far from the solution
on a cone or a tangency is not one damping brings in.

## Far sides of circles, and Onshape's conics (C-68, 2026-12-20)

Of SketchGraphs' constraints, 2 251 are distances to the far side of a
circle, which gcs had not, and 8 737 are on Onshape's conics. Which far
side each distance is was counted with a temporary probe in the converter
(the value of the dimension against what each side measures): a line to a
circle 1 028, a point to a circle 274, two circles 915 (outside one another,
to the far side of both 718, of one 16; one inside the other 181), and 34
match no side (the data disagrees with itself). Every one between two
circles is between two points on the line through the centres, each on one
side of its circle.

`PointCircleDistance` and `CircleLineDistance` take `far`, and
`CircleCircleDistance` takes `far1` and `far2`, written only where true: a
document of before reads and writes as it did, and a near side solves as it
did, to the bit. The converter takes the side the value and the geometry
agree on (the near one where none does, counted).

| SketchGraphs | Before | After |
|---|---:|---:|
| Far-side distances converted | 0 | 2 217 |
| Of them, not met as stored to 1e-9 of the size | | 1 (2e-7) |
| Sketches converted | 364 774 | 366 042 |
| Met as stored with no conflict | 361 535 | 362 749 |
| Not solved from 0.01 / 0.1 off | 287 / 3 597 | 290 / 3 645 |
| In gcs's vocabulary, of 11 239 420 | 11 179 388 (99.47%) | 11 190 240 (99.56%) |
| The same without text, images and references to nothing | 99.86% | 99.96% |

(The 1 214 sketches more that are met as stored with no conflict solve
again much as the rest: 3 more do not from 0.01 off, stalled on a
horizontal, a parallel or a point on a line, not on a far side.)

An Onshape conic is a rational quadratic Bézier: its two ends, the point
where their tangents meet, and `rho`, which is the middle weight
`rho / (1 − rho)` with the others one. gcs's splines take weights, and a
spline of degree two with those is that curve (`tests/conics.rs`: a quarter
circle at `rho = √2 − 1`, a parabola at a half, a line tangent at a point
on it). So a point or a tangent on a conic, its length and its `rho` are
counted in gcs's vocabulary: of the 8 737, 133 are not (a distance between
a spline and a conic, a coincidence on a conic alone). Not done: converting
them (no spline is converted yet), and a `rho` that a solve is to find (a
spline's weights are data). Nor are lines a fillet has cut down to nothing,
which keep a direction in Onshape (5 379 sketches).

## Sketches people drew in FreeCAD (C-47, 2026-12-21)

The second phase of the real corpora: the FreeCAD parts library
(`freecad-library` in `xtask/sources.toml`), parts people drew in FreeCAD and
gave to the library under CC-BY 3.0. It is a git repository, so the source is
pinned by a commit (`abe9eaf`, 2026-11-21) rather than by a file's SHA-256:
`cargo xtask corpus fetch` lists the commit's tree once, takes the 3 237
FreeCAD documents in it (876 MB; 346 of their paths are not ASCII, so each is
kept under its git object id) and checks each against the tree's size and
object id. Eight at a time, from `raw.githubusercontent.com`, it took under
an hour.

`corpus census freecad-library`: 3 237 documents, written by FreeCAD 0.14 to
1.1 (1 512 by 0.15, 592 by 0.18, 481 by 0.19, 90 by 1.0 and 1.1); 2 643 hold
sketches, 8 372 in all (geometry a sketch: median 5, 99% 35, most 513): lines
44 061, arcs 8 564, circles 6 056, B-splines 1 630, points 1 187, ellipses
and arcs of them 12. 2 714 sketches have expressions on their constraints
(7 285; the value the document keeps is the expression's), 1 215 link
geometry outside the sketch, and 828 keep that geometry (`ExternalGeo`,
FreeCAD 1.0 on: the two axes, then what is linked). The licence each
document states: 1 778 FreeCAD's default "All rights reserved", 411 "same
license as FreeCAD", 762 Creative Commons Attribution of some wording, 249
with ShareAlike or NonCommercial, 15 CC0 or the public domain; 1 487 name
who made them.

`corpus convert freecad-library` (`xtask/src/fcsketch.rs`) takes each sketch
where FreeCAD solved it (millimetres); the axes and the origin are two lines
held, external geometry the document keeps is held, and what a constraint
ties to geometry it does not keep is held where it is (2 463 constraints).

| | |
|---|---:|
| Sketches | 8 372 |
| Converted | 8 324 (35 have no constraint; 13 are left out: a line of no length, a circle of no radius, a coincidence or a point on a curve naming a point the geometry has not, an angle of two arcs' ends) |
| Constraints, driving and switched on | 160 419 (75 more are for reference) |
| Converted | 160 397 (99.99%) |

All of FreeCAD's kinds but refraction (`SnellsLaw`, none in the library) are
in gcs's vocabulary: tangency and perpendicularity edge to edge, at an end on
a curve, end to end and by way of a point; distances of points, lines and
circles; the internal alignment of an ellipse's axes and foci and of a
B-spline's poles and knots. A pole's circle has the pole's weight for its
radius from FreeCAD 0.20 on, and is held so (gcs holds weights as data); 27
older ones are drawn otherwise and keep their radius free. A tangency at a
circle's centre (one) is FreeCAD's angle there, of no direction: what holds
is the centre on the curve.

`corpus report freecad-library`, at the tree of this entry:

| As stored, residual / size | Sketches |
|---|---:|
| ≤ 1e-12 | 8 127 |
| 1e-12 to 1e-9 | 187 |
| 1e-9 to 1e-6 | 5 |
| 1e-6 to 1e-3 | 2 |
| > 1e-3 | 3 |

- **As stored**, 172 088 of the 172 118 gcs constraints are met to 1e-9 of
  the size (99.98%). The three sketches beyond 1e-3 have a radius
  dimensioned 22.5 drawn at 20: FreeCAD saved them without solving after
  the dimension changed. The rest are within FreeCAD's own tolerance
  (3e-5 of the size at most, a tangency's contact off by the square root of
  it).
- **Diagnosis as stored**: nothing left free in 7 679 (92%), redundancy in
  1 855 (22%), a conflict in 1.
- **Solved again.** Of the 8 313 met as stored with no conflict, 8 306 solve
  from 0.01 off (99.92%) and 8 147 from 0.1 (98.0%). The seven from 0.01:
  three stalled, three collapsed a piece no longer than the start is off,
  one ran out of iterations. Of the 7 679 with nothing left free, 7 417
  come back from 0.01 off (96.6%) and 6 078 from 0.1 (79.2%), against
  99.5% and 97.8% of SketchGraphs' sketches. Most of the difference is not
  the sketches': `Sketch::drift_free_params` draws an arc's ends off by the
  amount as an angle, in radians, where every length is drawn off by it in
  the drawing's unit, so an arc of a sketch 300 mm across is turned by up to
  3 radians at 0.01 off, and one in metres (SketchGraphs) by 0.003. Of the
  262 from 0.01 off, 231 say `BranchFlip` (an end-to-end tangency gone the
  other way round, which FreeCAD's tangency, holding the angle at 0 or a
  half turn, would not allow). That is C-73.
- **Time**: the solve from 0.01 off, median 0.042 ms, 99% 0.68 ms, most
  38 ms; the diagnosis, median 0.044 ms, 99% 0.38 ms.

**A gate.** `cargo xtask corpus sample freecad-library 40` writes 40 of the
sketches into `tests/real_sketches/manifest.json`, one a document, from the
documents that name who made them and state a licence that lets them be
copied with credit (an Attribution licence without ShareAlike,
NonCommercial or NoDerivatives, CC0, the public domain), met as stored with
no conflict, of 3 to 80 entities; taken in turn from each of the 239 mixes
of constraint kinds among the 1 099 that qualify. Who drew each, what it is
and where, and what was changed, are in `tests/real_sketches/README.md`.
`tests/real_sketches.rs` holds gcs to what it made of them: met as stored,
the same freedoms and redundancy and no conflict, and drawn off by 0.01 of
the size (seeded by the id), solved, and back where a solve from as stored
goes where it was (26 of the 40; 27 have nothing left free). Real sketches
are now in the gate; SketchGraphs' may not be passed on.

**The report, corrected.** Two things it measured of every sketch were not
what it said:

- *As stored* was the residual of a solve of no iterations, and a solve sets
  first what one equation alone fixes (the radius of a circle with one
  dimension and nothing else): the three sketches FreeCAD did not solve read
  as met. It is now the residual of every equation where the sketch is,
  computed without a solve.
- *Back* compared every number with the one stored: an arc's end a whole
  turn on counted as somewhere else, and so did geometry FreeCAD left within
  its tolerance of the solution (a tangency's contact as far off as the
  square root of that). It is now where a solve from as stored goes, each
  angle once round.

On SketchGraphs (the same tree but for the report):

| SketchGraphs | Report before | Corrected |
|---|---:|---:|
| As stored ≤ 1e-12 / 1e-12–1e-9 / 1e-9–1e-6 / 1e-6–1e-3 / > 1e-3 | 362 936 / 416 / 356 / 388 / 1 946 | 362 486 / 526 / 393 / 393 / 2 244 |
| Met as stored with no conflict | 362 749 | 362 407 |
| Not solved from 0.01 / 0.1 off | 290 / 3 645 | 298 / 3 649 |
| Nothing left free, back from 0.01 / 0.1 off (of 254 441) | 252 508 / 248 131 | 253 111 / 248 715 |

The 8 more that do not solve from 0.01 off were read before as not met:
the solve of no iterations set one of a few redundant dimensions that
disagree a little (C-64), and put the rest off by more than 1e-9. Seven of
them converge now with `ConvergedRedundant` a little above 1e-9 of the size,
one runs out of iterations.

The SolveSpace tests (the second half of the phase) are not done yet.

## Arcs drawn off along them (C-73, 2026-12-21)

`Sketch::drift_free_params(amp, seed)` moves every free number of a sketch
by up to `amp`. A contact's place and an offset's ends were slid along their
curve by that much; an arc's ends were turned by `amp` radians. The report
draws a sketch off by a share of its size, so a FreeCAD sketch 300 mm across
had its arcs' ends turned by up to 3 radians at 0.01 off, and a SketchGraphs
sketch 0.05 m across by up to 0.0005: in metres arcs were hardly drawn off at
all. Now an arc's end (of a circle, an ellipse, a hyperbola or a parabola)
is slid along the arc by up to `amp`, as a line's end moves by up to `amp`;
the sketches of a 3D sketch's workplanes drift as 2D sketches do (they had
not even their contacts slid). `tests/scale.rs` draws the same sketch off in
millimetres and in metres: the lengths by the same share, the angles alike.

At the tree of this entry, with the report as corrected above (before the
change: the numbers of the entry above):

| | Turned by `amp` radians | Slid by `amp` |
|---|---:|---:|
| FreeCAD library, not solved from 0.01 / 0.1 off (of 8 313) | 7 / 166 | 4 / 44 |
| FreeCAD library, nothing left free, back from 0.01 / 0.1 off (of 7 679) | 7 417 / 6 078 | 7 350 / 7 027 |
| SketchGraphs, not solved from 0.01 / 0.1 off (of 362 407) | 298 / 3 649 | 715 / 4 985 |
| SketchGraphs, nothing left free, back from 0.01 / 0.1 off (of 254 441) | 253 111 / 248 715 | 253 009 / 247 299 |

The sketches in millimetres solve more from 0.1 off, now that their arcs are
not spun round; those in metres fail more, now that their arcs are drawn off
at all. Of SketchGraphs' 715 from 0.01 off: a line or a circle came to
nothing, one no longer than the start is off 324 (an arc's length counted
now, not its radius), a longer one 240; out of iterations 57; stalled 55;
called off 15; the rest converged short of 1e-9 of the size. The 240 are
arcs two to seven times as long as the start is off that collapse to a
point: a slot of two half circles of 9 mm and two lines tangent to them,
drawn off by 4 mm, stalls with both radii at nothing, the damped re-solve
(C-66) and the re-solve with the sizes held (C-67) collapsing them again.
That is C-74.

The report now says why a sketch with nothing left free that solved did not
come back (`astray`): the start turned a line or an arc over (its direction
reversed, its radius negative), the solve did, or neither (it found another
solution, saying `BranchFlip` where a tangency or an angle turned the other
way). From 0.01 off:

| | FreeCAD library | SketchGraphs |
|---|---:|---:|
| The start turned over a piece no longer than it is off | 149 | 192 |
| The solve turned one over | 1 | 31 |
| Another solution, `BranchFlip` | 127 | 29 |
| Another solution | 46 | 102 |
| The start turned over a longer piece | 0 | 4 |

(In the FreeCAD library before the change, the report built from a stash
of it: the solve turned over a piece longer than the start is off 52, the
start one no longer 25, another solution 157 and 17.) A start that turns a
piece over says nothing of which way it goes; the rest are solutions as near
the start as the stored one.
The two tests of far starts in `tests/corpus.rs` were picked from a sweep
of the 2D corpus drawn off by 3 (1 560 starts): with arcs slid, six do not
converge, five restarts solve five of them, and two run the dogleg out and
are solved by the damped steps.

## SolveSpace's own tests (C-47, 2026-12-21)

The other half of the second phase: the models SolveSpace's tests load
(`solvespace-tests`: `test/` of its repository at `bce2a5c`, 256 `.slvs`
files, 4 MB, GPL — used here, not passed on). Each is a small model, most
of them one constraint or one request drawn in a workplane, many saved by
three versions of SolveSpace. SolveSpace solves a model a group at a time,
with what earlier groups made held, so a case is a group with constraints:
271 of them.

`xtask/src/slvsketch.rs` reads a group drawn in a workplane as a gcs sketch
in the workplane's coordinates: its lines, circles, arcs, cubics (a spline
of degree three over the four points) and datum points where SolveSpace
solved them, and what a constraint names of earlier groups (the origin, an
edge of an extrusion) held. Of the 680 constraints of those groups (27 more
are for reference), 652 are converted; the ones that tie two measures by a
value — a difference of lengths, a line as long as an arc, a line as long
as a point is from another, two points as far from two lines — go by way of
a variable, each measure a dimension whose expression is in it. Not
converted: 25 on a plane or a face (a point in a plane, at a distance from
one, symmetric about one, a line's middle on one), which a 2D sketch has
not, and 3 distances along a line's direction (`PROJ_PT_DISTANCE`), which
gcs's 2D sketch has not (its 3D sketch has `PointDistanceAlongDir`).
Groups left out: 46 drawn free in 3D (their 52 constraints are counted, 45
of them of kinds gcs's 3D sketch has, not converted), 30 of solids (an
extrusion's constraints on its faces, a link, a rotation), 21 with a
constraint not converted, one with a circle of no radius; 173 written.

`corpus report solvespace-tests`: 171 of the 173 are met as stored; the
other two SolveSpace saved unsolved on purpose (`core/sketch/stale`, and
`constraint/large_dimensions/perpendicular_4m`, which it solves when it
loads it). No conflict, no redundancy; 19 have nothing left free. Drawn off
by 0.01 and by 0.1 of the size, all 171 solve again, and the 19 come back.
The solve from 0.01 off takes 0.02 ms at the median and 0.2 to 0.7 ms at
most (two runs).

## An arc's ends weighed by the length they sweep (C-74, 2026-12-21)

With an arc's ends drawn off along it (C-73), 240 of SketchGraphs' sketches
that did not solve again from 0.01 off had an arc or a line longer than the
start is off come to nothing. The smallest: a slot, two half circles of
radius 9 mm and two lines from their ends, each tangent to the arc it
leaves, the centres one above the other and nothing dimensioned, in a
drawing whose size is 0.41 m, drawn off by 4 mm. The solve took both radii
to nothing in 93 iterations; so did the damped re-solve (C-66), and holding
the two radii at the sizes they started with (C-67) could not converge: the
lines tie them to be equal, and they started unequal.

What a step weighed a turn of an arc's end as did it. Of the steps that meet
the equations a solve takes the shortest, measured in the parameters; an
arc's ends are angles, the rest lengths. A component smaller than a unit
took the angles in units of its size (C-71), so a radian of the slot's ends
weighed as 0.41 m, where it moves an end by 9 mm: the shortest step turned
the ends little and moved the lines and the radii instead, until the radii
were nothing, where every equation of a slot is met (its tangencies, taken
at the point where they touch, are the radius times the line's turn there,
`ρθ`, and are met at no radius too). In millimetres, at a size above one, a
radian weighed as a millimetre, the ends were cheap, and the slot solved.

Now an end of an arc (of a circle, an ellipse, a hyperbola or a parabola)
is taken in units of how far it moves along the arc where the solve
starts: a turn weighs as the length of arc it sweeps, at any size of arc
and of drawing (a speed below a millionth of the component's unit counts as
that). The slot of `tests/degenerate.rs`, from 32 starts off by half its
radius:

| Slot 18 across | Before: kept its radii / iterations | After |
|---|---:|---:|
| In millimetres (radius 9) | 32 / 524 | 32 / 498 |
| In metres (radius 0.009) | 0 / 3 490 | 32 / 389 |

C-71 tried this weighing first (by an arc's radius) and did not keep it:
the half disc of `tests/degenerate.rs` solved from 143 of 200 starts 0.1 off
instead of 200. Its arcs' ends were then drawn off by an angle, by up to 0.8
radians there; drawn off along the arc, the half disc and the D of C-71
solve from every start, before and after:

| From 0.01 / 0.1 off | Before | After |
|---|---:|---:|
| Half disc, radius 8 / 0.008 (of 200) | 200 / 200, 200 / 200 | 200 / 200, 200 / 200 |
| D 0.0375, 0.375 and 37.5 wide (of 300) | 300 / 300 each | 300 / 300 each |

The corpora, against the tree of the entry on arcs drawn off along them:

| | Before | After |
|---|---:|---:|
| SketchGraphs: met as stored with no conflict | 362 407 | 362 406 |
| not solved again from 0.01 / 0.1 off | 715 / 4 985 | 344 / 4 471 |
| of those, an arc or a line longer than the start is off came to nothing | 240 / 219 | 9 / 69 |
| one no longer than the start is off came to nothing | 324 / 3 507 | 208 / 3 121 |
| from 0.01: out of iterations, stalled, called off at 10 s | 57, 55, 15 | 46, 48, 7 |
| nothing left free, back from 0.01 / 0.1 off (of 254 441) | 253 009 / 247 299 | 253 012 / 247 285 |
| a solve from 0.01 off, median / 99% | 0.044 / 4.38 ms | 0.044 / 3.97 ms |
| FreeCAD library: not solved again from 0.01 / 0.1 off (of 8 313) | 4 / 44 | 5 / 44 |
| nothing left free, back from 0.01 / 0.1 off (of 7 679) | 7 350 / 7 027 | 7 349 / 7 024 |
| SolveSpace's tests | all solve, all back | the same |

From 0.01 off 400 SketchGraphs sketches solve that did not, and 29 do not
that did: 16 with a piece no longer than the start is off come to nothing, 9
out of iterations (4 of them within 1e-9 of the size), 2 with a longer one,
one stalled and one called off; from 0.1 off, 828 and 314. The one more of
the FreeCAD library runs out of iterations within 1e-9 of its size: an arc
of radius 80 tangent inside it to two of radius 2, which converged in 69
iterations and takes 190. Of the 9 left where a longer piece collapses, 7
were among the 715: in five a line 10 to 69 times as long as the start is
off comes to nothing (a line's length is a length, and weighed as one), in
two arcs about 4 and 13 times as long (one with a line).

The diagnosis weighs no steps, but where it reads a component as conflicting
it solves that first, on a copy, and reads it where the solve leaves it
(since 0.2.0). Three SketchGraphs sketches read otherwise, each with a
dependent constraint met as stored to 1e-16 of the size that reads as
conflicting or not as a solve moves the sketch by 1e-13 of it: one more
reads as conflicting (so one fewer is met as stored with no conflict), one
fewer does, and one has one more constraint redundant.

Tried and not kept: a contact's place and an offset's ends weighed by how
far they move along their curves as well. The corpora measured the same,
but a point dragged by a contact on a circle followed it less like a point
held on the circle (2.9e-6 apart at most over a drag of 40 frames, 5.8e-7
before; `tests/contacts.rs` asks for 1e-6), and a flip of the tangency at a
contact on an ellipse's offset (`offset-band-j0` of the 2D corpus) was no
longer undone by a flip back, which ended 2.7 away. They are weighed as C-71
has them.

Tests: the far starts of `tests/corpus.rs` swept again (1 560 starts drawn
off by 3): four do not converge (six before), restarts solve three of them
(`length-span-a240-j10` from seed 2 still stalls in every restart), and
`offset-round-j10` from seeds 1 and 2 converge by damped steps.
`tests/offset.rs`: at a size of 1e4 the bulging outline's offset half a
unit in now ends `ConvergedToPrecision` at 2.4e-10 after 3 iterations,
where it came to 1.1e-11 in 4; its arcs, of radius 1.3e5, place their ends
to some 6e-11, and the test takes a solve to the precision of the numbers
as converged at that size. The 2D corpus of the gate is as it was but for
`alternatives` finding 744 (741), a far start of the probe that is not
gated (`middle-arc-h1`, drawn off by 3) solving to another solution 5 away,
and, of the 30 394 constraints `what_if` adds, one read as conflicting that
read as redundant, as the diagnosis reads it too.

## Cams, paths and couplings in the assembly corpus (C-18, 2026-12-21)

The generated assembly corpus has a `mechanism` family: three each of a belt
(two hinges coupled, ratios 1.7, 2.2 and 2.7), a linear coupler (two slides,
-0.6 to -0.96), a lead screw (a hinge and a slide, 0.12 to 0.19 a radian), a rod
laid on a slide across a held one (at 0.4, 1.2 and 2.0 radians), a disc cam with
a roller on a slide, and an arm turning and sliding on a shaft with its pin in
a circular slot; every one driven or held to nothing left free and turned
anyhow. Solved from every body at the origin, all 18 converge; the diagnosis
reads nothing free and no conflict, every body well defined; drawn off by 0.05
and back, they come back within 3e-13. Drawn off by 3, the three lead screws
come back a whole lead away (a turn of the screw is read within a turn) and one
cam on the other side of its disc: four more of the hard flips the corpus
counts (8, of 688 round trips). Of the defined cases, 12 more have other
solutions (`alternatives`): 47 of 344, 215 in all (35 of 326, 183, before).

## Judged and varied, on one thread (C-32, 2026-12-21)

`cargo xtask corpus throughput <source>` takes each 2D sketch of a corpus and
times `interchange::evaluate` (a solve on a copy from where it stands, and a
diagnosis there: what the query `evaluate` answers), and, of a sketch with a
dimension that has a value of its own, `Sketch::solve_variants` of eight
variants of the first, 1% to 8% larger. One thread (xtask builds gcs without
`rayon`), each called off after 10 s.

| | FreeCAD part library (all) | SketchGraphs (first 20 000) |
|---|---:|---:|
| `evaluate`: sketches a second | 1 911 | 434 |
| median / 99%, ms | 0.225 / 7.61 | 0.212 / 16.84 |
| converged; fully defined | 100%; 73.7% | 99.6%; 33.9% |
| `solve_variants`: variants a second | 3 725 | 329 |
| a set of eight: median / 99%, ms | 0.419 / 22.2 | 0.540 / 372 |
| variants that converge | 94.2% | 69.6% |
| called off | 0 | 4 sets |

The 2D sketches of SketchGraphs are more and larger, and many of their
dimensions repeat others: a variant of one of those no longer meets the rest,
which is most of the variants that do not converge, and the slowest.

## The WebAssembly build, the same to the last bit (C-39, 2026-12-22)

The binding (`bindings/wasm`) built for `wasm32-unknown-unknown` and given its
JavaScript by `wasm-bindgen` (the size is of `gcs_wasm_bg.wasm`, gzipped with
`-9`); the time is of solving the 67 documents of `bindings/wasm/agreement.json`
once each, the mean of 100 passes in Node 26 after the first, three runs:

| build | size | gzipped | a pass |
|---|---:|---:|---:|
| `release` (0.2.0: 2.3 MB) | 6 786 275 | 1 625 524 | 3.9 – 4.9 ms |
| `release`, the name section stripped | 5 274 745 | 1 511 016 | — |
| link-time optimised, one codegen unit (the profile `wasm`) | 4 684 539 | 1 427 984 | 3.7 ms |
| the same, `opt-level = "s"` | 3 697 041 | 1 000 303 | 5.0 – 5.2 ms |

Of the code (5.4 MB of `release`'s 6.8), the rest is the names of its
functions (1.2 MB), which `wasm-bindgen --remove-name-section` takes out
(`strip = true` would take the section that says the features too, which
wasm-bindgen reads). The profile `wasm` was the third row: CI builds it, writes
its size in the job's summary and fails past 5 MiB.

**Made for size (2026-12-23).** By then the binding had grown with the
library (surfaces, interference) to 5 232 593 bytes, ten kilobytes under the
limit. Built again each way, the 67 documents of `agreement.json` the same to
the last bit in all of them; the time is of solving a grid of 30 × 30 points
(1800 parameters, the median of seven cold solves) and of the binding's own
test:

| opt-level | size | grid solve | test.mjs |
|---|---:|---:|---:|
| 3 (as it was) | 5 232 593 | 9.9 ms | 214 ms |
| 2 | 4 989 178 | — | 175 ms |
| `"s"` (the profile now) | 3 945 206 | 14.0 ms | 155 ms |
| `"z"` | 3 379 840 | 16.0 ms | 156 ms |
| 3 for gcs, `"s"` for the rest | 5 279 714 | 12.2 ms | — |

A module a quarter smaller starts sooner; a large solve takes two fifths
longer, inside a frame still. Optimising the rest for size and gcs for speed
gives nothing: with everything at link time, everything is in gcs.

**The same to the last bit.** `agreement.json`: every sixth case of the 2D
corpus that is no conflict and is written in less than 6000 characters, 67,
solved by a native build (Windows, MSVC). The WebAssembly binding agreed in 62
to the last bit; the other five (an angle, a chain of bearings, hyperbolas, a
gardener's ellipse) a residual or a parameter one rounding apart — the sines,
arcs and hyperbolic functions of Windows' C library and of the one a
WebAssembly build carries round their last bit differently. With those
functions the `libm` crate's in gcs (`src/portable.rs`) and in glam (its
`libm` feature), all 67 agree, and the native solve is as fast (the 2D corpus,
558 cases: 235 ms either way).

## One component's factorisation on several threads (C-09, 2026-12-23)

A cold solve of the grid of 5000 parameters held by distances (38 ms), timed
part by part with temporary probes: the component's plan 6.4 ms, the
analysis of the pattern 9.3, the linear models 11.1 (of the
factorisations in them and the analysis together 9.3), the polish and the
end 5, the Jacobians 2.2, the residuals 0.7. The plan and the order are
graph walks one step after another; the Jacobians are 6%. What can be shared
out is the factorisation.

Its supernodes' tree is top-heavy: on that grid the supernodes above
subtrees of a quarter of a thread's share hold 81.5% of the work, the largest
subtree under 1%, the longest path from a leaf to the root 47%. So the
subtrees side by side (each supernode taking from those before it in the
order it would one after the other, from lists worked out from the pattern,
each block made once and kept) were slower on their own, and the supernodes
above them have their columns worked out side by side as well (each column
takes from those before it in the order it would, and nothing but it writes
to it). Both the same to the last bit as one supernode after another, at 2 to
24 threads (`cholesky::tests`). One factorisation, the median of fifteen, 24
threads:

| Grid | Parameters | Work | One after another | Shared out |
|---|---:|---:|---:|---:|
| 50 × 50 | 5 000 | 1.1e7 | 1.8 ms | 3.6 ms |
| 80 × 80 | 12 800 | 5.6e7 | 7.0 ms | 10.3 ms |
| 150 × 150 | 45 000 | 4.4e8 | 49.4 ms | 40.7 ms |
| 250 × 250 | 125 000 | 2.4e9 | 618 ms | 207 ms |

A factorisation of a few milliseconds is cut too fine for threads to gain
(its top supernodes are tens of microseconds each), so it is shared out only
above a work of 2e8; below, nothing changes. A cold solve of 45 000
parameters, the least of five: 774 ms before, 648 after (the medians 1366
and 1072; the machine is noisy at that size). Assembling the Jacobian's rows
side by side, the same to the last bit as well, was not done: 6% of the
solve at 5000 parameters, and at the sizes where threads pay the
factorisation is far the larger part.

## Fuzzing (C-48, 2026-12-22)

`cargo +nightly fuzz run <target> fuzz/corpus/<target> fuzz/seeds/<target> --
-max_total_time=3600 -timeout=60 -rss_limit_mb=4096`, the four side by side on
one machine (Windows, the address sanitizer's runtime on the path), an hour
each:

| target | inputs run | time | edges | features | corpus | crashes |
|---|---:|---:|---:|---:|---:|---:|
| `request_sketch` | 876 204 | 3601 s | 20855 | 73775 | 3059 | 0 |
| `request_space` | 1 026 910 | 3601 s | 26723 | 88151 | 3287 | 0 |
| `request_assembly` | 955 878 | 3601 s | 20319 | 67343 | 3288 | 0 |
| `read_document` | 15 571 642 | 3601 s | 7293 | 19219 | 3056 | 0 |

None crashed, ran out of memory or past the minute an input may take. One input
of `request_assembly` was slow (18 s): a joint driven to 277 radians in one
frame, which a drive follows a step at a time, in a build with its debug
assertions (the analytic Jacobian checked against differences at every solve)
and the sanitizer; built for release it takes 0.03 s, and 2770 radians 0.19 s.
A drive takes as long as the way is: the protocol puts no limit in time on it.

The seeds (`fuzz/seeds/`, 329 files): 80 requests of each family, the ones
the protocol's tests make that are answered (`GCS_FUZZ_SEEDS=fuzz/seeds cargo
test -p gcs-host --test agent --test families -- --test-threads=1` writes
them), and 89 small documents of the three corpora. `cargo test -p gcs-host
--test fuzz_corpus` runs them through the targets' code on the stable
toolchain.

## Branch stability (C-51, 2026-12-22)

How often a change turns a model over, on the three corpora: `cargo test
--release --test corpus --test space3d_corpus --test assembly_corpus
branch_stability -- --nocapture` (each gated exactly; unoptimised, every
eighth 2D case and every fourth assembly). Three changes:

- **Dimension jumps.** Every dimension (and drive) of a case its dimensions
  determine set to ten times its value and solved, set back and solved; then a
  tenth of it the same. A value out of reach is no flip (counted as not
  reached).
- **Far moves.** Every case with nothing left free, each hold moved by (1000,
  −500) or (1000, −500, 300): a sketch solved from where it is drawn, an
  assembly from where it stood; compared with its solution moved with its
  holds (a case whose solution does not go with its holds is left out).
- **Drags.** Every case left free, dragged by its first free point (a 2D or 3D
  sketch) or a point of its first free body (an assembly) 0.4 out along a slant
  and back, twelve frames each way.

A trip turns over when a solve or a frame says so (`BranchFlip`: said), or when
it ends elsewhere without saying (silent): back at its value further than the
round-trip tolerance from where it was, more than 1e-4 from the moved solution,
a 2D drag with a constraint on another side (`Sketch::sides`), a frame that
does not converge.

| | jumps (reached) | said | silent | far | said | silent | drags (frames) | said | silent | back within |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 2D | 12 016 (11 867) | 13 | 0 | 425 | 6 | 0 | 43 (1 032) | 0 | 0 | 4.1e-3 |
| 3D | 116 (59) | 0 | 0 | 60 | 0 | 0 | 36 (864) | 0 | 0 | 2.0e-8 |
| assemblies | 576 (571) | 0 | 9 | 347 | 0 | 0 | 15 (360) | 2 | 0 | 1.5e-2 |

(The first measure, C-51, before C-77 and C-78: 2D 18 silent jumps,
assemblies 29 silent jumps and 11 silent far moves; 3D 33 drags, 792 frames,
before splines were dragged by a control point.)

What turns over:

- 2D, said: a fillet's length, an inner circle's distance and a round offset
  driven ten times out (13), and four copies and two parabolic dishes drawn
  with their holds apart, moved far (6). Silent: none. The circle chain's 18
  (its circles held level and tangent in a row, a radius ten times as large
  putting the next circle on the near side of it, as near from where it stood;
  neither the tangency nor the level has a side, only the two together) are
  walked since C-77: a large jump whose solve moves something against, or
  far from, where the derivatives take it is walked too.
- Assemblies, silent: the chain's links, held by a hinge line and a right angle
  between two directions, the angle made ten times that — a half turn, where
  the two ways round about the hinge meet, so that from there back either is as
  near (8); a cam's drive taken round three times and back, a drive not being
  walked (1). Since C-78 an assembly solved from poses walks a large jump of a
  distance, an angle or a mate, which brings the chain back from a tenth of its
  angle (20 before), and moves a part whose holds have all moved alike with
  them, which keeps the turns of screws, racks and lead screws (9 before) and
  the side of crossed rods (2 before). Said: the drag of a part held at a point
  stops short where it would turn over (2).
- The check costs: in the 2D run, 26 466 large jumps that arrived had their
  derivatives taken, 16 s of the 26 the run takes (6 s before), and 315 of them
  were walked. A jump to twice the value or half is not checked: from a quarter
  of a change on, the doublings and halvings of the corpus's round trips took
  twice as long, and turned nothing over.
- Back at its cursor's start, a 2D sketch or an assembly left free is where the
  path took its free motions (4.1e-3, 1.5e-2): no side has changed.

## Rigid groups and sub-assemblies (C-19, 2026-12-21)

A rigid group is bodies that move as one (`ConstraintSystem::add_rigid_group`).
They stay bodies of the system, and the constraints on them stay as they were
added; a solve and a diagnosis take the system with every constraint on a
body of a group carried onto the body that stands for it (its points,
directions, frames and faces put in that body's frame, exactly), and the
other bodies of the group no unknowns. A sub-assembly
(`ConstraintSystem::add_subassembly`) put in rigid is one such group, its
constraints suppressed; put in flexible, its constraints are solved with the
rest.

Ten sub-assemblies of fifty bodies each (a base and a chain of forty-nine,
each hinged on the one before with its hinge driven), each locked to a
grounded body where it is put: 501 bodies. Every body moved off by up to
0.01 and turned by up to 0.01 radians (and 0.1), solved and then diagnosed,
the median of seven, two runs (`tests/subassembly.rs`,
`report_rigid_subassemblies`, release):

| | Rigid | Flexible (laid out flat) |
|---|---:|---:|
| Solve from 0.01 off | 0.85 ms, 10 iterations | 6.7–6.9 ms, 30 iterations |
| Solve from 0.1 off | 0.74–0.82 ms, 10 iterations | 7.2–7.6 ms, 40 iterations |
| Diagnosis at the solution | 0.51–0.59 ms | 8.4–9.2 ms |

Both come out with nothing left free. Rigid, an assembly of 501 bodies is
solved as one of 11, and its sub-assemblies' 980 constraints are not
equations; flat, each chain is 300 unknowns.

The other queries read a group as one body too (`status`, `conflicts`,
`what_if`, `advise`, `auto_dimensions`, `sensitivities`); what each body of
it does (`mobility`, `freedoms`, `derivatives`) is read off the system with
each of them locked to the body that stands for its group, so it is exact
for each. A system with no group is solved and diagnosed as before, to the
bit: the full test suite is unchanged.

## What a re-solve keeps, beyond 2D (2026-12-17)

A 3D sketch and an assembly now keep their components and plans from one
solve to the next, as a 2D sketch has since P3.4, and every family keeps with
a component's plan the ordering of its sparse factor (C-05). Before this, a
re-solve of the two large fixtures spent most of its time laying out again
what had not changed. Timed piece by piece once, with temporary probes:

- On the assembly chain of 500 bodies (3000 columns), one solve after a
  change of one value took about 17 ms. Of that, 10.6–11 ms was ordering the
  sparse factor (once per solve, in the first Newton step). Another 1.2 ms
  was the plan of its one cluster, and 1.0 ms the grounded equations and
  their clusters. The two Newton steps and the polish were the rest.
- On the braced truss of 780 parameters, a solve after a point was moved
  took about 3 ms. The ordering was 1.5 ms of that and the plan 0.2 ms.

The probe, a release build run outside the repository, works as follows:

- **Truss.** The braced truss is over-determined (four ties per point for
  three freedoms), so changing one of its values alone is a contradiction.
  Instead, a free point is moved by 1e-3, a different one each time, and the
  truss is solved again.
- **Assembly chain.** The angle of one body is changed by ±0.01 rad, a
  different body each time.

Each case was run 21 times; the figures are the medians. The build of
`b24d0a4` and the build with this change took turns over three rounds, and
the table gives the range of the three medians:

| Re-solve | Before | After |
|---|---:|---:|
| truss 780, a point moved (2 iterations) | 3.1–3.3 ms | 1.35–1.46 ms |
| truss 780, nothing changed | 0.43–0.53 ms | 0.19–0.23 ms |
| truss 360, a point moved | 1.46–1.64 ms | 0.52–0.64 ms |
| assembly chain 500, one angle (2 iterations) | 15.4–16.7 ms | 4.8–5.3 ms |
| assembly chain 500, nothing changed | 14.0–14.5 ms | 2.4–2.6 ms |
| assembly chain 100, one angle | 3.1–5.3 ms | 0.84–0.95 ms |
| 2D chain of 100 rectangles (1800 parameters), one width | 0.27–0.42 ms | 0.26–0.38 ms |

The 2D chain kept its plans before this change too. Its blocks are too small
to have a sparse factor, so there was no ordering to save.

`tests/plan_cache.rs` checks the 3D sketch and the assembly as it checks the
2D sketch. A model that was solved before an edit, and so may reuse what it
kept, gives the same result, bit for bit, as one built in the edited state
and never solved. The edits tested are:

- a value edit;
- structural edits;
- an edit made directly to the public list;
- a clone edited on its own;
- for the assembly, a selection of components cut across its clusters.

## Damped steps after a dogleg that runs out (2026-12-18)

A solve whose dogleg runs out of iterations is now made once more from its
start with Levenberg–Marquardt steps (C-01). This section measures what that
buys and what it costs.

**Random linkages.** The probe is the one of P7.4 (2026-12-04), rebuilt on
the current API. It makes a random tree of joints at a random pose and
closes loops by distances, balls or hinges. There are 5, 10 and 20 bodies,
with 1, n/5 and n/3 loops, and 60 starts a line: even seeds from the origin,
odd seeds with the parts anywhere. That is 1620 starts, solved with 0, 1, 5
and 20 restarts. Release build, one run each:

| Restarts | Solved before | Solved after | Time before | Time after |
|---:|---:|---:|---:|---:|
| 0 | 1414 | 1495 | 4.5 s | 5.3 s |
| 1 | 1507 | 1542 | 6.0 s | 7.2 s |
| 5 | 1584 | 1603 | 8.8 s | 8.6 s |
| 20 | 1603 | 1613 | 16.6 s | 14.5 s |

The line of 20 bodies with six ball loops, per start:

| Restarts | Before | After |
|---:|---|---|
| 0 | 30 of 60, 68 iterations, 13.9 ms | 47 of 60, 91 iterations, 19.3 ms |
| 5 | 49 of 60, 217 iterations, 36.8 ms | 58 of 60, 185 iterations, 34.7 ms |
| 20 | 52 of 60, 482 iterations, 91 ms | 58 of 60, 298 iterations, 75 ms |

Without restarts, a start that fails now takes up to twice as long to say
so. With restarts, fewer starts need another one, and the total comes out
even or ahead.

**The 2D corpus from far off.** The corpus's 1437 solvable cases are each
drawn off by 1, 3, 10 and 30 times their size, three seeds each: 5748
starts. Before the change, 27 failed (0, 8, 9 and 10 by amplitude); now 17
fail (0, 5, 5 and 7). Five restarts solve 15 of the 17. The two left are
the cases past a limit.

**Solves that converge.** They take the same path as before, through one
more dispatch on how a step is bounded. Criterion, the build of `ef01dd0` and
the build with the change in turn, two rounds, each against the HEAD run just
before it. The 17 solve and drag benchmarks moved by −12% to +13%, and not
the same way twice: `sketch/solve_chain/198` +13% then +1.7%,
`space/solve_truss/60` +10% then −3.8%, `assembly/drag_frame/39` +12% then
−1.1%, `space/solve_truss/780` −3.3% then −6.1%. None was slower in both
rounds. `tests/work.rs` counts the same iterations as before.

## The tightly coupled grid, again (2026-12-18)

The grid of "A tightly coupled grid and a long chain, by hand", with the
probe rebuilt outside the repository. Each size is solved once, from cold,
in a fresh process. The build of `83b4229` and the build with this change
took turns over five rounds; the table gives the medians in ms.

| Grid | Parameters | Before | After |
|---|---:|---:|---:|
| 10 × 10 | 200 | 1.46 | 1.55 |
| 20 × 20 | 800 | 7.06 | 5.30 |
| 30 × 30 | 1800 | 18.7 | 10.8 |
| 40 × 40 | 3200 | 43.4 | 23.2 |
| 50 × 50 | 5000 | 80.9 | 39.1 |

The five rounds of 5000 parameters after the change ran 38.7–42.3 ms (the
200 parameters, 1.2–1.7 ms either way, are within the noise). The
plan set 50 ms for it (P2).

Where a cold solve of 5000 parameters went, timed once with temporary
probes:

| Part | Before | After |
|---|---:|---:|
| Plan of the component (blocks, layouts) | 7–9 ms | 8 ms |
| Analysis of the pattern | 34 ms, of it the order 29.7 | 7.5 ms, of it the order 3–4 |
| Each factorisation (5: four iterations and the polish) | 3.2–3.7 ms | 1.7 ms |
| Conjugate-gradient steps per factorisation | 1–2 | 1–2 |

The order is the same idea, minimum degree, found on the quotient graph
instead of the elimination graph. Its factor has 137 500 entries below the
diagonal, against 147 440 before. Where little fills in, the elimination
graph is the cheaper of the two (110–140 µs against 200 or more on the 642
columns of the drag fixtures), so it is still taken while what it joins
stays below eight entries for each entry of the graph: 3.2 times on the
drag fixtures, 95 to 427 times on the grids. The drag fixtures keep their
order, and their figures are level (three alternating rounds with the
probe: a drag's start on the free chain 517–551 µs before, 543–565 after,
on the braced one 526–587 and 537–598; frames overlap). `faer` 0.24.4 on the same graph, exported
from gcs, gave 136 392 with its AMD in 0.51 ms; its numeric Cholesky of that
pattern (simplicial, its own choice) took 2.7 ms.

The diagnosis was tried with the new order too: on this grid `diagnose()`
took 12 ms instead of 37 and `status()` 39 instead of 94. It is not taken
(see the roadmap), so its figures are as before.

**The other benchmarks.** The first full run, with the quotient graph's
order for every factor and the supernodes' overheads as first written,
found a drag's start 62–85% slower, its frames 16–34% and the diagnosis of
the 40-body star 12%, in both rounds; the order taken edge by edge while
it is cheap, and three changes to the factor and its solve, came of it.
With them, two alternating rounds of all the benchmarks: the first ran
slow throughout (the 54-parameter chain, which the change does not reach,
13.7% slower), the second has every one within 7%. Checked with probes,
four alternating rounds each: a drag's start and frames level, the star's
diagnosis level, the 40-body assembly chain solved 17% quicker (335 µs to
280), the star level; the diagnoses of the 792-parameter chain and the
80-point truss 4% slower by their medians, less than the spread between
runs of one build (427–495 µs on the chain).

## Not covered yet

- The work the fixtures take is gated: `tests/work.rs` counts the Newton
  iterations of every fixture above that solves or drags (shared from
  `benches/common/mod.rs`) and fails when one takes more than it did in
  `benches/work.json`, by more than a tenth or one. A count does not depend
  on the machine. Their time is gated against the commit before, not against
  these numbers (C-52): CI's job `timegate` builds the benchmarks of both and
  runs them on its machine in turns, three rounds, each at its fastest
  (`tools/timegate.py`), and fails when one is more than 1.3 times as slow.
  Tried here on nine of them, this commit against four before (no change to
  the solver between): 0.85 to 1.00.

## planegcs's own sketches, translated (C-41, 2026-12-22)

`tools/vs-planegcs/migration.mjs` (by hand: planegcs is LGPL, installed
outside the package) builds a small sketch for each kind of geometry and
constraint `bindings/wasm/planegcs.mjs` translates, in planegcs's JSON, drawn
off what it asks, and solves it with `@salusoft89/planegcs` 1.3.0 and with the
WebAssembly binding. Each then solves from the other's answer: taking it means
nothing moves (1e-7).

| Cases | Same answer | Each takes the other's, same freedoms | Checked against FreeCAD's meaning | Differ |
|---|---|---|---|---|
| 74 | 52 | 16 | 6 | 0 |

77 of planegcs's 83 constraint types are translated, and every one is in a
case. The 16 that agree but differ are under-defined (an ellipse's minor
radius left free, a circle tangent to a line anywhere along it): each solver
moves the free part its own way. The 6 checked against FreeCAD's meaning are
what planegcs 1.3.0 cannot run: `equal_radii_ee`, `equal_radii_ahah` and
`equal_focus` trap its WebAssembly; it reads every `alignmentType` of
`internal_alignment_point2ellipse` (and `2hyperbola`) as 0; `tangent_at_bspline_knot`
at an end knot fails. planegcs's binding gives a B-spline four numbers of its
own (its ends), which nothing holds: it counts four freedoms more than gcs.
`bindings/wasm/planegcs_cases.json` keeps the cases and planegcs's answers;
`bindings/wasm/planegcs_check.mjs` checks a build against them without
planegcs (74 of 74).

## The typed 3D sketch and assembly in the bindings (C-40, 2026-12-22)

The WebAssembly module (`gcs_wasm_bg.wasm` of the profile `wasm`, gzipped with
`-9`) with the classes `SpaceSketch`, `SpaceDrag`, `Assembly` and `Motion`
and the `edit` and `query` of each class:

| build | size | gzipped |
|---|---:|---:|
| before (C-39) | 4 684 539 | 1 427 984 |
| the classes, a value of JavaScript read straight into its type | 5 045 631 | 1 507 273 |
| the same, read into a JSON value first, then into its type | 4 969 920 | 1 463 419 |

A value of JavaScript is its JSON text; read straight into a constraint, a
point or a cursor, each type had a reader of text of its own beside the reader
of a JSON value the requests use. Read as a value first, the two are one: 76
KB less. The classes cost 285 KB (6%; 35 KB gzipped). CI fails past 5 MiB,
273 KB on.

## Sensitivities from one factorisation (C-27, 2026-12-22)

A hundred `sensitivities` of a chain of 44 rectangles (706 parameters, one
component), each the distance of a corner from the origin, the best of five
runs (optimised, Windows; `tests/second_derivatives.rs`, ignored, with
`--ignored --nocapture`):

| how | a hundred |
|---|---:|
| `Sketch::sensitivities`, each on its own | 55.8 ms |
| one `Sketch::sensitivity_probe`, asked a hundred times | 5.5 ms |

The answers are the same to the last bit; the probe keeps the components and
the elimination of each set of them a driven dimension reaches.

## Parts as meshes of triangles (C-22, 2026-12-23)

`rigid3d::clearance` of a ball of radius one given as a mesh (an icosahedron
cut finer, its corners on the sphere) against a ball of radius 0.3 or against
itself, the mean of 200 (20 for two meshes) after one, optimised, Windows:

| triangles | made | ball apart | ball 0.1 in | ball inside | mesh apart | mesh 0.1 in |
|---:|---:|---:|---:|---:|---:|---:|
| 1 280 | 3.0 ms | 0.005 ms | 0.08 ms | 0.15 ms | 0.03 ms | 0.74 ms |
| 20 480 | 44 ms | 0.017 ms | 1.15 ms | 1.85 ms | 0.20 ms | 5.2 ms |

Apart, the tree passes over all but the boxes nearest: a few microseconds.
Into each other, each triangle that crosses is looked behind, each point a ray
and a nearest point. The first try walked two trees in the order of their
children, not nearest first (11.7 ms apart at 20 480), and took only the
corners of the triangles that cross, which lie on the line where the surfaces
meet: two balls 0.0967 into each other read 0.021 deep. The corners where the
two boxes overlap read 0.0961.
