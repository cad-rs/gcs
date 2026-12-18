"""gcs and planegcs on the same problems, on the same machine (tracking item C-46).

Every case of the 2D corpus's solver-neutral export
(`tests/corpus/planegcs_export.json`) that planegcs can be given (points,
lines, circles, arcs; the constraints mapped below; what is held held) is
built for planegcs from the export, and for gcs from the case's own document
(the corpus's benchmark export), so that each solves exactly what the corpus
authored. Then, for each case:

- both diagnose it as drawn: degrees of freedom, conflicting and redundant
  constraints (planegcs's own `diagnose`, which FreeCAD runs before a solve);
- both solve it from where it is drawn, timed (the median of a few cold
  solves); planegcs with DogLeg, its default, and, where that fails, again
  from the start with Levenberg-Marquardt and then BFGS, the chain FreeCAD's
  sketcher falls back on;
- one judge here reads what each left and evaluates every constraint as gcs
  defines it, so that "solved" means the same for both, whatever each says;
- a case that is to solve is drawn off again by several amounts, the same way
  for both, and solved from there: solved or not, and back where it was or on
  another branch.

Then a grid of n x n points with a distance along every edge, one component
that neither can split, for how the two scale.

planegcs is LGPL: this lives outside the workspace and the package, CI does
not run it, and nothing of it is in gcs. Run from the repository root:

    GCS_BENCHMARK=<dir> cargo test --release --all-features --test corpus \\
        export_benchmark -- --ignored
    uvx maturin build --release -m bindings/python/Cargo.toml -o <dist>
    uv run --no-project --python 3.13 --with planegcs==0.9.6 \\
        --with <dist>/gcs-<version>-cp39-abi3-<platform>.whl \\
        python -I tools/vs-planegcs/compare.py <dir>/sketch [repeats] [--grid N]

(`--grid N`: the largest grid, 40 by default; planegcs's dense algebra takes
minutes past that.)

Its results are recorded in benches/BASELINE.md.
"""

from __future__ import annotations

import json
import math
import random
import statistics
import sys
import time
from collections import Counter, defaultdict
from pathlib import Path

import gcs
import planegcs
from planegcs import Algorithm, Sketch, SolveStatus

# How near a constraint has to be met, for the judge: of a drawing of size s,
# 1e-8 · max(1, s). Both solvers aim at 1e-10.
JUDGE = 1e-8
# How near two solutions are to be one, relative to the drawing: as the
# corpus's round trips have it, a thousand times looser at an exact tangency,
# where a solution is only fixed to about the root of the tolerance.
SAME = {"tangent": 1e-3}
SAME_ELSE = 1e-6
# The amounts a case is drawn off by, and how many times each.
AMOUNTS = (0.1, 1.0, 3.0)
TRIES = 2
SEED = 0x76732D70


class Unsupported(Exception):
    """What planegcs is not given (and why)."""


# ── building for planegcs ───────────────────────────────────────────────────


class Built:
    """A case built for planegcs: the sketch, and how to read it."""

    def __init__(self) -> None:
        self.sk = Sketch()
        # Per entity: (kind, ids).
        self.entities: list[tuple[str, dict]] = []
        # Per constraint tag: the index of the constraint of the export.
        self.tags: dict[int, int] = {}


def held(entity: dict) -> list[bool]:
    flags = entity.get("fixed")
    return list(flags) if flags else [False] * len(entity["params"])


def build_planegcs(case: dict, params: list[list[float]] | None = None) -> Built:
    """The case for planegcs, its entities at `params` (as the export lays
    them out) or where they are drawn."""
    b = Built()
    sk = b.sk

    def param(value: float, fixed: bool) -> int:
        return sk.add_param(value, fixed=fixed)

    def point(x: float, y: float, fx: bool, fy: bool) -> int:
        return sk.add_point_from_params(param(x, fx), param(y, fy))

    for k, e in enumerate(case["entities"]):
        kind = e["kind"]
        p = params[k] if params is not None else e["params"]
        h = held(e)
        if kind == "point":
            b.entities.append(("point", {"p": point(p[0], p[1], h[0], h[1])}))
        elif kind == "line":
            a = point(p[0], p[1], h[0], h[1])
            c = point(p[2], p[3], h[2], h[3])
            b.entities.append(("line", {"a": a, "b": c, "line": sk.add_line(a, c)}))
        elif kind == "circle":
            centre = point(p[0], p[1], h[0], h[1])
            r = param(p[2], h[2])
            b.entities.append(("circle", {"c": centre, "r": r, "circle": sk.add_circle(centre, r)}))
        elif kind == "arc":
            cx, cy, r, a0, a1 = p
            centre = point(cx, cy, h[0], h[1])
            whole = all(h)
            start = point(cx + r * math.cos(a0), cy + r * math.sin(a0), whole, whole)
            end = point(cx + r * math.cos(a1), cy + r * math.sin(a1), whole, whole)
            rp, s0, s1 = param(r, h[2]), param(a0, h[3]), param(a1, h[4])
            arc = sk.add_arc(centre, start, end, rp, s0, s1)
            b.entities.append(("arc", {"c": centre, "s": start, "e": end, "r": rp, "arc": arc}))
        else:
            raise Unsupported(f"entity {kind}")

    def at(ref: list) -> int:
        """The point of [entity, position]: 1 start (or the point), 2 end,
        3 centre, 4 and 5 an arc's start and end."""
        kind, ids = b.entities[ref[0]]
        key = {
            ("point", 1): "p",
            ("line", 1): "a",
            ("line", 2): "b",
            ("circle", 3): "c",
            ("arc", 3): "c",
            ("arc", 4): "s",
            ("arc", 5): "e",
        }.get((kind, ref[1]))
        if key is None:
            raise Unsupported(f"point {ref[1]} of a {kind}")
        return ids[key]

    def of(entity: int, *kinds: str) -> tuple[str, dict]:
        kind, ids = b.entities[entity]
        if kind not in kinds:
            raise Unsupported(f"a {kind} where a {'/'.join(kinds)} is wanted")
        return kind, ids

    def xy(point_id: int) -> tuple[int, int]:
        return sk.get_point_param_ids(point_id)

    for index, c in enumerate(case["constraints"]):
        kind = c["kind"]
        tags: list = []
        if kind == "Unsupported":
            raise Unsupported(f"unsupported {c.get('variant', '?')}")
        elif kind == "Fixed":
            tags = list(sk.fix_point(at(c["point"]), c["x"], c["y"]))
        elif kind == "Coincident":
            tags = [sk.coincident(at(c["p1"]), at(c["p2"]))]
        elif kind in ("Horizontal", "Vertical"):
            _, line = of(c["line"], "line")
            tags = [(sk.horizontal if kind == "Horizontal" else sk.vertical)(line["line"])]
        elif kind == "LineLength":
            _, line = of(c["line"], "line")
            tags = [sk.set_p2p_distance(line["a"], line["b"], c["value"])]
        elif kind == "PointDistance":
            tags = [sk.set_p2p_distance(at(c["p1"]), at(c["p2"]), c["value"])]
        elif kind in ("DistanceX", "DistanceY"):
            # gcs: x1 - x2 = value; planegcs: param2 - param1 = diff.
            axis = 0 if kind == "DistanceX" else 1
            a, z = xy(at(c["p1"]))[axis], xy(at(c["p2"]))[axis]
            tags = [sk.difference(z, a, param(c["value"], True))]
        elif kind in ("Radius", "Diameter"):
            k, round_ = of(c["circle"], "circle", "arc")
            name = f"set_{k}_{'radius' if kind == 'Radius' else 'diameter'}"
            tags = [getattr(sk, name)(round_[k], c["value"])]
        elif kind == "Midpoint":
            _, line = of(c["line"], "line")
            tags = [sk.symmetric_point(line["a"], line["b"], at(c["point"]))]
        elif kind == "SymmetricPoint":
            tags = [sk.symmetric_point(at(c["p1"]), at(c["p2"]), at(c["about"]))]
        elif kind == "PointOnCircle":
            k, round_ = of(c["circle"], "circle", "arc")
            on = sk.point_on_circle if k == "circle" else sk.point_on_arc
            tags = [on(at(c["point"]), round_[k])]
        elif kind in ("Parallel", "Perpendicular"):
            _, l1 = of(c["l1"], "line")
            _, l2 = of(c["l2"], "line")
            tags = [getattr(sk, kind.lower())(l1["line"], l2["line"])]
        elif kind == "Angle":
            _, l1 = of(c["l1"], "line")
            _, l2 = of(c["l2"], "line")
            tags = [sk.set_l2l_angle(l1["line"], l2["line"], c["angle"])]
        elif kind == "Tangent" and "circle2" in c:
            _, c1 = of(c["circle"], "circle", "arc")
            _, c2 = of(c["circle2"], "circle", "arc")
            tags = [sk.tangent_circumf(c1["c"], c2["c"], c1["r"], c2["r"], internal=not c["external"])]
        elif kind == "Tangent":
            k, round_ = of(c["circle"], "circle", "arc")
            _, line = of(c["line"], "line")
            touch = sk.tangent_line_circle if k == "circle" else sk.tangent_line_arc
            tags = [touch(line["line"], round_[k])]
        else:
            raise Unsupported(f"constraint {kind}")
        for tag in tags:
            b.tags[int(tag)] = index
    return b


def read_planegcs(b: Built) -> list[list[float]]:
    """Where each entity is, as the export lays its parameters out."""
    sk = b.sk
    out = []
    for kind, ids in b.entities:
        if kind == "point":
            out.append(list(sk.get_point(ids["p"])))
        elif kind == "line":
            out.append([*sk.get_point(ids["a"]), *sk.get_point(ids["b"])])
        elif kind == "circle":
            info = sk.get_circle(ids["circle"])
            out.append([*info.center, info.radius])
        else:
            info = sk.get_arc(ids["arc"])
            out.append([*info.center, info.radius, info.start_angle, info.end_angle])
    return out


# ── the judge ───────────────────────────────────────────────────────────────


def point_of(case: dict, geometry: list[list[float]], ref: list) -> tuple[float, float]:
    kind = case["entities"][ref[0]]["kind"]
    p = geometry[ref[0]]
    pos = ref[1]
    if kind == "point" or (kind == "line" and pos == 1):
        return p[0], p[1]
    if kind == "line" and pos == 2:
        return p[2], p[3]
    if pos == 3:
        return p[0], p[1]
    angle = p[3] if pos == 4 else p[4]
    return p[0] + p[2] * math.cos(angle), p[1] + p[2] * math.sin(angle)


def residuals(case: dict, geometry: list[list[float]]) -> list[float]:
    """Every constraint of the case on `geometry`, as gcs defines it."""
    at = lambda ref: point_of(case, geometry, ref)  # noqa: E731
    dist = lambda a, b: math.hypot(a[0] - b[0], a[1] - b[1])  # noqa: E731

    def line(e: int) -> tuple[tuple[float, float], tuple[float, float]]:
        p = geometry[e]
        return (p[0], p[1]), (p[2], p[3])

    def unit(e: int) -> tuple[float, float]:
        a, b = line(e)
        n = dist(a, b) or 1.0
        return (b[0] - a[0]) / n, (b[1] - a[1]) / n

    out = []
    for c in case["constraints"]:
        k = c["kind"]
        if k == "Fixed":
            p = at(c["point"])
            out += [p[0] - c["x"], p[1] - c["y"]]
        elif k == "Coincident":
            a, b = at(c["p1"]), at(c["p2"])
            out += [a[0] - b[0], a[1] - b[1]]
        elif k == "Horizontal":
            a, b = line(c["line"])
            out.append(a[1] - b[1])
        elif k == "Vertical":
            a, b = line(c["line"])
            out.append(a[0] - b[0])
        elif k == "LineLength":
            a, b = line(c["line"])
            out.append(dist(a, b) - c["value"])
        elif k == "PointDistance":
            out.append(dist(at(c["p1"]), at(c["p2"])) - c["value"])
        elif k == "DistanceX":
            out.append(at(c["p1"])[0] - at(c["p2"])[0] - c["value"])
        elif k == "DistanceY":
            out.append(at(c["p1"])[1] - at(c["p2"])[1] - c["value"])
        elif k == "Radius":
            out.append(geometry[c["circle"]][2] - c["value"])
        elif k == "Diameter":
            out.append(2 * geometry[c["circle"]][2] - c["value"])
        elif k == "Midpoint":
            a, b = line(c["line"])
            p = at(c["point"])
            out += [p[0] - (a[0] + b[0]) / 2, p[1] - (a[1] + b[1]) / 2]
        elif k == "SymmetricPoint":
            a, b, m = at(c["p1"]), at(c["p2"]), at(c["about"])
            out += [a[0] + b[0] - 2 * m[0], a[1] + b[1] - 2 * m[1]]
        elif k == "PointOnCircle":
            g = geometry[c["circle"]]
            out.append(dist(at(c["point"]), (g[0], g[1])) - g[2])
        elif k in ("Parallel", "Perpendicular", "Angle"):
            u, v = unit(c["l1"]), unit(c["l2"])
            cross, dot = u[0] * v[1] - u[1] * v[0], u[0] * v[0] + u[1] * v[1]
            # gcs's angle is met where sin(angle - θ) is nothing: θ or θ + π.
            alpha = {"Parallel": 0.0, "Perpendicular": math.pi / 2}.get(k, c.get("angle", 0.0))
            out.append(math.sin(alpha) * dot - math.cos(alpha) * cross)
        elif k == "Tangent" and "circle2" in c:
            g, h = geometry[c["circle"]], geometry[c["circle2"]]
            d = dist((g[0], g[1]), (h[0], h[1]))
            out.append(d - (g[2] + h[2]) if c["external"] else d - abs(g[2] - h[2]))
        elif k == "Tangent":
            g = geometry[c["circle"]]
            a, b = line(c["line"])
            n = dist(a, b) or 1.0
            across = ((b[0] - a[0]) * (g[1] - a[1]) - (b[1] - a[1]) * (g[0] - a[0])) / n
            out.append(abs(across) - abs(g[2]))
    return out


def size_of(geometry: list[list[float]]) -> float:
    return max([1.0] + [abs(v) for p in geometry for v in p])


def met(case: dict, geometry: list[list[float]]) -> bool:
    r = residuals(case, geometry)
    if not all(math.isfinite(v) for v in r):
        return False
    return max([0.0] + [abs(v) for v in r]) <= JUDGE * size_of(geometry)


def same(case: dict, a: list[list[float]], b: list[list[float]]) -> bool:
    """Whether two solutions of the case are one."""
    tolerance = SAME.get(case["family"], SAME_ELSE)
    return apart(case, a, b) <= tolerance * size_of(a)


def drawn(case: dict) -> list[list[float]]:
    return [list(e["params"]) for e in case["entities"]]


def apart(case: dict, a: list[list[float]], b: list[list[float]]) -> float:
    """How far two solutions are apart, an arc's angles a turn apart none."""
    most = 0.0
    for e, p, q in zip(case["entities"], a, b):
        for k, (x, y) in enumerate(zip(p, q)):
            d = abs(x - y)
            if e["kind"] == "arc" and k >= 3:
                d = abs(math.remainder(x - y, math.tau))
            most = max(most, d)
    return most


# ── each solver ─────────────────────────────────────────────────────────────


def gcs_doc(doc: dict, params: list[list[float]] | None, case: dict) -> str:
    """The case's document, its entities at `params` where given."""
    if params is not None:
        sketch = doc["model"]["sketch"]
        sketch = {**sketch, "params": list(sketch["params"])}
        for e, p in zip(sketch["entities"], params):
            sketch["params"][e["param_start"] : e["param_start"] + len(p)] = p
        doc = {**doc, "model": {**doc["model"], "sketch": sketch}}
    return json.dumps(doc)


def by_gcs(case: dict, doc: dict, repeats: int, params=None) -> dict:
    text = gcs_doc(doc, params, case)
    times = []
    for _ in range(repeats):
        sk = gcs.Sketch.from_json(text)
        t = time.perf_counter()
        result = sk.solve()
        times.append(time.perf_counter() - t)
    geometry = [sk.entity_params(k) for k in range(len(case["entities"]))]
    return {
        "says": result["converged"],
        "met": met(case, geometry),
        "time": statistics.median(times),
        "geometry": geometry,
    }


def attempt(case: dict, algorithm, repeats: int, params) -> dict:
    """One algorithm of planegcs from the start, timed."""
    times = []
    for _ in range(repeats):
        b = build_planegcs(case, params)
        t = time.perf_counter()
        status = b.sk.solve(algorithm)
        times.append(time.perf_counter() - t)
    geometry = read_planegcs(b)
    return {
        "says": status == SolveStatus.Success,
        "status": status.name,
        "met": met(case, geometry),
        "time": statistics.median(times),
        "geometry": geometry,
    }


def by_planegcs(case: dict, repeats: int, params=None) -> dict:
    """DogLeg; where it does not report success, Levenberg-Marquardt and
    then BFGS, each from the start: the chain of FreeCAD's sketcher. What
    the chain ends with, and what DogLeg did by itself."""
    dogleg = attempt(case, Algorithm.DogLeg, repeats, params)
    out = {**dogleg, "dogleg": dogleg, "by": "DogLeg"}
    for algorithm in (Algorithm.LevenbergMarquardt, Algorithm.BFGS):
        if out["says"]:
            break
        took = attempt(case, algorithm, 1, params)
        out = {**took, "time": out["time"] + took["time"], "dogleg": dogleg, "by": algorithm.name}
    return out


def diagnoses(case: dict, doc: dict, repeats: int) -> tuple[dict, dict]:
    """What each makes of the case as drawn, and how long it takes."""
    times = []
    for _ in range(repeats):
        sk = gcs.Sketch.from_json(json.dumps(doc))
        t = time.perf_counter()
        d = sk.diagnose()
        times.append(time.perf_counter() - t)
    ours = {
        "dof": d["dof"],
        "conflicting": sorted(set(d["conflicting"])),
        "redundant": sorted(set(d["redundant"]) | set(d["partially_redundant"])),
        "time": statistics.median(times),
        # The least sets that conflict (what gcs names a conflict by).
        "minimal": [sorted(c["constraints"]) for c in sk.conflicts()] if d["conflicting"] else [],
    }
    times = []
    for _ in range(repeats):
        b = build_planegcs(case)
        t = time.perf_counter()
        r = b.sk.solver.diagnose(Algorithm.DogLeg)
        times.append(time.perf_counter() - t)
    to_index = lambda tags: sorted({b.tags[t] for t in tags if t in b.tags})  # noqa: E731
    theirs = {
        "dof": r.dof,
        "conflicting": to_index(r.conflicting),
        "redundant": sorted(set(to_index(r.redundant)) | set(to_index(r.partially_redundant))),
        "time": statistics.median(times),
    }
    return ours, theirs


def drawn_off(case: dict, rng: random.Random, amount: float) -> list[list[float]]:
    """The case drawn off by `amount`: each parameter that is not held moved
    by up to that, either way (an arc's angles by as many radians)."""
    out = []
    for e in case["entities"]:
        p, h = list(e["params"]), held(e)
        for k in range(len(p)):
            if not h[k]:
                p[k] += amount * (2 * rng.random() - 1)
        out.append(p)
    return out


# ── the grid ────────────────────────────────────────────────────────────────


def grid(n: int) -> dict:
    """n x n points a distance of 1 apart along every edge, a corner and its
    two neighbours held, drawn a little off (as tools/vs-ezpz has it)."""
    entities, constraints = [], []
    for r in range(n):
        for c in range(n):
            dx = 0.06 * ((r * 7 + c * 13) % 11) / 11 - 0.03
            dy = 0.06 * ((r * 5 + c * 3) % 13) / 13 - 0.03
            entities.append({"kind": "point", "params": [c + dx, r + dy]})
    for r in range(n):
        for c in range(n):
            here = r * n + c
            if c + 1 < n:
                constraints.append({"kind": "PointDistance", "p1": [here, 1], "p2": [here + 1, 1], "value": 1.0})
            if r + 1 < n:
                constraints.append({"kind": "PointDistance", "p1": [here, 1], "p2": [here + n, 1], "value": 1.0})
    constraints.append({"kind": "Fixed", "point": [0, 1], "x": 0.0, "y": 0.0})
    constraints.append({"kind": "DistanceX", "p1": [1, 1], "p2": [0, 1], "value": 1.0})
    constraints.append({"kind": "DistanceY", "p1": [n, 1], "p2": [0, 1], "value": 1.0})
    return {"entities": entities, "constraints": constraints}


def grid_gcs(case: dict) -> gcs.Sketch:
    sk = gcs.Sketch()
    for e in case["entities"]:
        sk.add_point(*e["params"])
    for c in case["constraints"]:
        p = lambda ref: {"Point": ref[0]}  # noqa: E731
        k = c["kind"]
        if k == "PointDistance":
            sk.add_constraint({k: {"p1": p(c["p1"]), "p2": p(c["p2"]), "distance": c["value"]}})
        elif k == "Fixed":
            sk.add_constraint({k: {"point": p(c["point"]), "x": c["x"], "y": c["y"]}})
        else:
            sk.add_constraint({k: {"p1": p(c["p1"]), "p2": p(c["p2"]), "distance": c["value"]}})
    return sk


# ── the run ─────────────────────────────────────────────────────────────────


def main() -> None:
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    docs = Path(args[0])
    repeats = int(args[1]) if len(args) > 1 else 5
    largest = int(sys.argv[sys.argv.index("--grid") + 1]) if "--grid" in sys.argv else 40
    export = Path(__file__).resolve().parents[2] / "tests" / "corpus" / "planegcs_export.json"
    corpus = json.loads(export.read_text(encoding="utf-8"))

    skipped: Counter = Counter()
    solved = defaultdict(Counter)
    told = defaultdict(Counter)
    notes = []
    times = defaultdict(lambda: [0, 0.0, 0.0, 0.0, 0.0])
    ratios, diagnosis_ratios = [], []
    far = defaultdict(Counter)
    far_families = defaultdict(Counter)
    print(f"gcs (this tree) and planegcs 0.9.6 on {export.name}, {repeats} repeats, the median")
    rng = random.Random(SEED)
    for case in corpus["cases"]:
        name, expect = case["id"], case["expect"]
        try:
            build_planegcs(case)
        except Unsupported as why:
            skipped[str(why)] += 1
            continue
        doc = json.loads((docs / f"{name}.json").read_text(encoding="utf-8"))
        ours, theirs = diagnoses(case, doc, repeats)
        g = by_gcs(case, doc, repeats)
        p = by_planegcs(case, repeats)
        row = solved[expect]
        row["cases"] += 1
        row["gcs"] += g["met"]
        row["gcs says"] += g["says"]
        row["DogLeg"] += p["dogleg"]["met"]
        row["DogLeg says"] += p["dogleg"]["says"]
        row["chain"] += p["met"]
        row["by LM or BFGS"] += p["met"] and p["by"] != "DogLeg"
        if g["says"] != g["met"] or p["dogleg"]["says"] != p["dogleg"]["met"]:
            notes.append(
                f"{name} ({expect}): gcs met {g['met']}, says {g['says']}; planegcs DogLeg met "
                f"{p['dogleg']['met']}, says {p['dogleg']['status']}; chain met {p['met']} by {p['by']}"
            )
        if g["met"] and p["met"] and expect != "under":
            if same(case, g["geometry"], p["geometry"]):
                row["same solution"] += 1
            else:
                here = drawn(case)
                nearer = "gcs" if apart(case, here, g["geometry"]) < apart(case, here, p["geometry"]) else "planegcs"
                row[f"{nearer} nearer the drawing"] += 1
                notes.append(f"{name} ({expect}): another solution; {nearer}'s is nearer the drawing")
        t = told[expect]
        t["cases"] += 1
        t["dof same"] += ours["dof"] == theirs["dof"]
        t["gcs conflict"] += bool(ours["conflicting"])
        t["planegcs conflict"] += bool(theirs["conflicting"])
        t["gcs redundant"] += bool(ours["redundant"])
        t["planegcs redundant"] += bool(theirs["redundant"])
        if expect == "conflict":
            theirs_set = set(theirs["conflicting"])
            minimal = [set(m) for m in ours["minimal"]]
            if any(m == theirs_set for m in minimal):
                t["planegcs names a least set"] += 1
            elif any(m < theirs_set for m in minimal):
                t["planegcs names more"] += 1
            elif any(theirs_set < m for m in minimal):
                t["planegcs names part of one"] += 1
            else:
                t["planegcs names another"] += 1
            t["planegcs named"] += len(theirs_set)
            t["gcs least"] += min((len(m) for m in minimal), default=0)
        if expect != "conflict" and ours["dof"] != theirs["dof"]:
            notes.append(f"{name} ({expect}): dof gcs {ours['dof']}, planegcs {theirs['dof']}")
        if g["met"] and p["dogleg"]["met"]:
            tm = times[case["family"]]
            tm[0] += 1
            tm[1] += g["time"] * 1e3
            tm[2] += p["dogleg"]["time"] * 1e3
            tm[3] += ours["time"] * 1e3
            tm[4] += theirs["time"] * 1e3
            ratios.append(p["dogleg"]["time"] / g["time"])
            diagnosis_ratios.append(theirs["time"] / ours["time"])
        if expect == "solve" and g["met"] and p["met"]:
            for amount in AMOUNTS:
                for _ in range(TRIES):
                    start = drawn_off(case, rng, amount)
                    fg = by_gcs(case, doc, 1, start)
                    fp = by_planegcs(case, 1, start)
                    f = far[amount]
                    f["starts"] += 1
                    # Back where its own solve from the drawing came out.
                    f["gcs solved"] += fg["met"]
                    f["gcs back"] += fg["met"] and same(case, g["geometry"], fg["geometry"])
                    f["DogLeg solved"] += fp["dogleg"]["met"]
                    f["chain solved"] += fp["met"]
                    f["chain back"] += fp["met"] and same(case, p["geometry"], fp["geometry"])
                    if amount == AMOUNTS[-1]:
                        family = far_families[case["family"]]
                        family["starts"] += 1
                        family["gcs back"] += fg["met"] and same(case, g["geometry"], fg["geometry"])
                        family["chain back"] += fp["met"] and same(case, p["geometry"], fp["geometry"])

    print(f"\nnot built for planegcs: {sum(skipped.values())}")
    for why, n in sorted(skipped.items()):
        print(f"  {n:>4}  {why}")
    print(
        "\nsolved, by the judge (expect: cases | gcs | planegcs DogLeg | chain (by LM or BFGS) |"
        " both the same solution | another, gcs's nearer the drawing | planegcs's nearer)"
        "\n  and what each says (gcs converged | planegcs DogLeg Success)"
    )
    for expect in sorted(solved):
        r = solved[expect]
        print(
            f"  {expect:<10} {r['cases']:>4} | {r['gcs']:>4} | {r['DogLeg']:>4} | {r['chain']:>4} ({r['by LM or BFGS']}) | "
            f"{r['same solution']:>4} | {r['gcs nearer the drawing']:>3} | {r['planegcs nearer the drawing']:>3}"
            f"   says {r['gcs says']:>4} | {r['DogLeg says']:>4}"
        )
    print("\ndiagnosis as drawn (expect: cases | same dof | conflict gcs, planegcs | redundant gcs, planegcs)")
    for expect in sorted(told):
        t = told[expect]
        print(
            f"  {expect:<10} {t['cases']:>4} | {t['dof same']:>4} | {t['gcs conflict']:>4} {t['planegcs conflict']:>4} | "
            f"{t['gcs redundant']:>4} {t['planegcs redundant']:>4}"
        )
    t = told["conflict"]
    print(
        f"  what planegcs names in a conflict, against gcs's least sets: the same {t['planegcs names a least set']},"
        f" more {t['planegcs names more']}, part of one {t['planegcs names part of one']},"
        f" another {t['planegcs names another']}; {t['planegcs named']} constraints named in all,"
        f" the least sets {t['gcs least']}"
    )
    print("\ncold solve and diagnosis, both solved (family: cases | solve gcs ms, planegcs ms | diagnose gcs ms, planegcs ms; summed)")
    for family in sorted(times):
        n, sg, sp, dg, dp = times[family]
        print(f"  {family:<16} {n:>4} | {sg:>9.3f} {sp:>10.3f} | {dg:>9.3f} {dp:>10.3f}")
    for label, rs in (("solve", ratios), ("diagnose", diagnosis_ratios)):
        if rs:
            rs.sort()
            geo = math.exp(sum(math.log(r) for r in rs) / len(rs))
            print(
                f"  {label}, planegcs / gcs per case: geometric mean {geo:.2f}, median {rs[len(rs) // 2]:.2f},"
                f" from {rs[0]:.2f} to {rs[-1]:.2f}"
            )
    print(
        "\ndrawn off and solved again, the cases to solve, each back where its own solve from the drawing came out"
        "\n  (amount: starts | gcs solved, back | planegcs DogLeg solved | chain solved, back)"
    )
    for amount in AMOUNTS:
        f = far[amount]
        print(
            f"  {amount:>4}: {f['starts']:>5} | {f['gcs solved']:>5} {f['gcs back']:>5} | "
            f"{f['DogLeg solved']:>5} | {f['chain solved']:>5} {f['chain back']:>5}"
        )
    print(f"  by family, drawn off by {AMOUNTS[-1]} (family: starts | gcs back | planegcs chain back)")
    for family in sorted(far_families):
        f = far_families[family]
        print(f"    {family:<16} {f['starts']:>4} | {f['gcs back']:>4} | {f['chain back']:>4}")
    print(f"\nnotes: {len(notes)}")
    for note in notes:
        print(f"  {note}")

    print(
        "\na tightly coupled grid (n: parameters | gcs ms solved | planegcs DogLeg ms solved |"
        " diagnose gcs ms, planegcs ms)",
        flush=True,
    )
    for n in (10, 20, 30, 40, 50):
        if n > largest:
            break
        case = grid(n)
        gt, pt, dg, dp = [], [], [], []
        for _ in range(repeats if n <= 20 else 1):
            sk = grid_gcs(case)
            t = time.perf_counter()
            gr = sk.solve()
            gt.append(time.perf_counter() - t)
            t = time.perf_counter()
            sk.diagnose()
            dg.append(time.perf_counter() - t)
            b = build_planegcs(case)
            t = time.perf_counter()
            status = b.sk.solve(Algorithm.DogLeg)
            pt.append(time.perf_counter() - t)
            pm = met(case, read_planegcs(b))
            b = build_planegcs(case)
            t = time.perf_counter()
            b.sk.solver.diagnose(Algorithm.DogLeg)
            dp.append(time.perf_counter() - t)
        ms = lambda xs: statistics.median(xs) * 1e3  # noqa: E731
        print(
            f"  {n:>3}: {2 * n * n:>5} | {ms(gt):>9.2f} {gr['converged']} | {ms(pt):>10.2f} {pm} ({status.name}) | "
            f"{ms(dg):>9.2f} {ms(dp):>10.2f}",
            flush=True,
        )


if __name__ == "__main__":
    main()
