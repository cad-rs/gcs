"""gcs and SolveSpace on the same problems, on the same machine (tracking item
C-46, its third part).

Every case of the 2D corpus's solver-neutral export
(`tests/corpus/planegcs_export.json`) that SolveSpace's library can be given
is built for SolveSpace from the export, and for gcs from the case's own
document (the corpus's benchmark export). SolveSpace solves a group at a
time with the groups before it held: what the case holds is put in group 1,
the rest in group 2, and group 2 is solved. A point held in one coordinate
only is held by a constraint to a point of group 1 (vertical or
horizontal), a radius held by a distance of group 1. Then, for each case:

- both diagnose it as drawn: degrees of freedom, and whether it conflicts or
  is redundant, with the constraints each names (SolveSpace's solve with its
  failed constraints worked out, which is how it diagnoses);
- both solve it from where it is drawn, timed (the median of a few cold
  solves; SolveSpace without working out the failed constraints);
- one judge here reads what each left and evaluates every constraint as gcs
  defines it, so that "solved" means the same for both, whatever each says;
- a case that is to solve is drawn off again by several amounts, the same way
  for both, and solved from there: solved or not, and back where it was or on
  another branch.

Then a grid of n x n points with a distance along every edge, one component
that neither can split, for how the two scale. Then the same for the 3D
corpus's families SolveSpace can say all of (its benchmark export, next to
the 2D one: `<dir>/space`, written by the 3D corpus's `export_benchmark`),
and a truss of tetrahedra, for how the two scale in 3D.

What SolveSpace's library has no way to say is left out, and counted: a
tangency of a line and a circle, or of two circles, that is not at an end
they share (SolveSpace's is only that), an angle with a sign (its angle is
between directions, either way round), a point of an arc that is held in its
angle, and every curve but lines, circles and arcs.

SolveSpace is GPL: this lives outside the workspace and the package, CI does
not run it, and nothing of it is in gcs. Run from the repository root:

    GCS_BENCHMARK=<dir> cargo test --release --all-features --test corpus \\
        export_benchmark -- --ignored
    uvx maturin build --release -m bindings/python/Cargo.toml -o <dist>
    uv run --no-project --python 3.13 --with slvs==3.3 \\
        --with <dist>/gcs-<version>-cp39-abi3-<platform>.whl \\
        python -I tools/vs-solvespace/compare.py <dir>/sketch [repeats] [--grid N]
        [--space-only]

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
import slvs
from slvs import ConstraintType as T
from slvs import ResultFlag

# The judge and the draws, as tools/vs-planegcs/compare.py has them.
JUDGE = 1e-8
SAME = {"tangent": 1e-3}
SAME_ELSE = 1e-6
AMOUNTS = (0.1, 1.0, 3.0)
TRIES = 2
SEED = 0x76732D70
# The group of what is held, and of what is solved.
HELD, FREE = 1, 2
RESULTS = {
    ResultFlag.OKAY: "Okay",
    ResultFlag.INCONSISTENT: "Inconsistent",
    ResultFlag.DIDNT_CONVERGE: "DidntConverge",
    ResultFlag.TOO_MANY_UNKNOWNS: "TooManyUnknowns",
    ResultFlag.REDUNDANT_OKAY: "RedundantOkay",
}


class Unsupported(Exception):
    """What SolveSpace is not given (and why)."""


def held(entity: dict) -> list[bool]:
    flags = entity.get("fixed")
    return list(flags) if flags else [False] * len(entity["params"])


# ── building for SolveSpace ─────────────────────────────────────────────────


class Built:
    """A case built for SolveSpace (its library keeps one sketch at a time):
    how to read it, and which constraint of the export each of its own is."""

    def __init__(self) -> None:
        # Per entity: (kind, handles).
        self.entities: list[tuple[str, dict]] = []
        # The handle of each constraint of SolveSpace's that is one of the
        # export's, and that one's index.
        self.tags: dict[int, int] = {}


def build_solvespace(case: dict, params: list[list[float]] | None = None) -> Built:
    """The case for SolveSpace, its entities at `params` (as the export lays
    them out) or where they are drawn."""
    slvs.clear_sketch()
    b = Built()
    wp = slvs.add_base_2d(HELD)
    normal = slvs.add_normal_3d(HELD, 1.0, 0.0, 0.0, 0.0)
    origin = slvs.add_point_2d(HELD, 0.0, 0.0, wp)
    axes = {
        "x": slvs.add_line_2d(HELD, origin, slvs.add_point_2d(HELD, 1.0, 0.0, wp), wp),
        "y": slvs.add_line_2d(HELD, origin, slvs.add_point_2d(HELD, 0.0, 1.0, wp), wp),
    }

    def point(x: float, y: float, hx: bool, hy: bool):
        """A point, held in what it is held in."""
        if hx and hy:
            return slvs.add_point_2d(HELD, x, y, wp)
        p = slvs.add_point_2d(FREE, x, y, wp)
        if hx or hy:
            anchor = slvs.add_point_2d(HELD, x, y, wp)
            along = T.VERTICAL if hx else T.HORIZONTAL
            slvs.add_constraint(FREE, along, wp, 0.0, ptA=p, ptB=anchor)
        return p

    for k, e in enumerate(case["entities"]):
        kind = e["kind"]
        p = params[k] if params is not None else e["params"]
        h = held(e)
        if kind == "point":
            b.entities.append(("point", {"p": point(p[0], p[1], h[0], h[1])}))
        elif kind == "line":
            a = point(p[0], p[1], h[0], h[1])
            c = point(p[2], p[3], h[2], h[3])
            group = HELD if all(h) else FREE
            b.entities.append(("line", {"a": a, "b": c, "line": slvs.add_line_2d(group, a, c, wp)}))
        elif kind == "circle":
            centre = point(p[0], p[1], h[0], h[1])
            r = slvs.add_distance(HELD if h[2] else FREE, p[2], wp)
            group = HELD if all(h) else FREE
            circle = slvs.add_circle(group, normal, centre, r, wp)
            b.entities.append(("circle", {"c": centre, "r": r, "circle": circle}))
        elif kind == "arc":
            cx, cy, r, a0, a1 = p
            whole = all(h)
            if (h[3] or h[4]) and not whole:
                raise Unsupported("an arc held in an angle and not whole")
            centre = point(cx, cy, h[0], h[1])
            start = point(cx + r * math.cos(a0), cy + r * math.sin(a0), whole, whole)
            end = point(cx + r * math.cos(a1), cy + r * math.sin(a1), whole, whole)
            arc = slvs.add_arc(HELD if whole else FREE, normal, centre, start, end, wp)
            if h[2] and not whole:
                slvs.diameter(FREE, arc, 2.0 * r)
            b.entities.append(("arc", {"c": centre, "s": start, "e": end, "arc": arc}))
        else:
            raise Unsupported(f"entity {kind}")

    def at(ref: list):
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

    for index, c in enumerate(case["constraints"]):
        kind = c["kind"]
        made = []
        if kind == "Unsupported":
            raise Unsupported(f"unsupported {c.get('variant', '?')}")
        elif kind == "Fixed":
            there = slvs.add_point_2d(HELD, c["x"], c["y"], wp)
            made = [slvs.coincident(FREE, at(c["point"]), there, wp)]
        elif kind == "Coincident":
            made = [slvs.coincident(FREE, at(c["p1"]), at(c["p2"]), wp)]
        elif kind in ("Horizontal", "Vertical"):
            _, line = of(c["line"], "line")
            made = [(slvs.horizontal if kind == "Horizontal" else slvs.vertical)(FREE, line["line"], wp)]
        elif kind == "LineLength":
            _, line = of(c["line"], "line")
            made = [slvs.distance(FREE, line["a"], line["b"], c["value"], wp)]
        elif kind == "PointDistance":
            made = [slvs.distance(FREE, at(c["p1"]), at(c["p2"]), c["value"], wp)]
        elif kind in ("DistanceX", "DistanceY"):
            # SolveSpace's projected distance is (A − B) along the line: gcs's
            # x1 − x2.
            axis = axes["x" if kind == "DistanceX" else "y"]
            made = [
                slvs.add_constraint(
                    FREE, T.PROJ_PT_DISTANCE, wp, c["value"], ptA=at(c["p1"]), ptB=at(c["p2"]), entityA=axis
                )
            ]
        elif kind in ("Radius", "Diameter"):
            k, round_ = of(c["circle"], "circle", "arc")
            value = 2.0 * c["value"] if kind == "Radius" else c["value"]
            made = [slvs.diameter(FREE, round_[k], value)]
        elif kind == "Midpoint":
            _, line = of(c["line"], "line")
            made = [slvs.midpoint(FREE, at(c["point"]), line["line"], wp)]
        elif kind == "SymmetricPoint":
            # About a point: the midpoint of the line between the two.
            between = slvs.add_line_2d(FREE, at(c["p1"]), at(c["p2"]), wp)
            made = [slvs.midpoint(FREE, at(c["about"]), between, wp)]
        elif kind == "PointOnCircle":
            k, round_ = of(c["circle"], "circle", "arc")
            made = [slvs.add_constraint(FREE, T.PT_ON_CIRCLE, wp, 0.0, ptA=at(c["point"]), entityA=round_[k])]
        elif kind in ("Parallel", "Perpendicular"):
            _, l1 = of(c["l1"], "line")
            _, l2 = of(c["l2"], "line")
            made = [getattr(slvs, kind.lower())(FREE, l1["line"], l2["line"], wp)]
        elif kind == "Angle":
            raise Unsupported("an angle with a sign (SolveSpace's is between directions)")
        elif kind == "Tangent":
            raise Unsupported("a tangency not at an end (SolveSpace's is only at a shared end)")
        else:
            raise Unsupported(f"constraint {kind}")
        for m in made:
            b.tags[int(m["h"])] = index
    return b


def value(h: int) -> float:
    return slvs.get_param_value(h)


def read_solvespace(b: Built) -> list[list[float]]:
    """Where each entity is, as the export lays its parameters out."""

    def xy(p: dict) -> tuple[float, float]:
        return value(p["param"][0]), value(p["param"][1])

    out = []
    for kind, ids in b.entities:
        if kind == "point":
            out.append(list(xy(ids["p"])))
        elif kind == "line":
            out.append([*xy(ids["a"]), *xy(ids["b"])])
        elif kind == "circle":
            out.append([*xy(ids["c"]), value(ids["r"]["param"][0])])
        else:
            c, s, e = xy(ids["c"]), xy(ids["s"]), xy(ids["e"])
            r = math.hypot(s[0] - c[0], s[1] - c[1])
            a0 = math.atan2(s[1] - c[1], s[0] - c[0])
            a1 = math.atan2(e[1] - c[1], e[0] - c[0])
            out.append([c[0], c[1], r, a0, a1])
    return out


def solve_solvespace(b: Built, failed: bool) -> tuple[str, int, list[int]]:
    """Solve group 2: what SolveSpace says, its degrees of freedom, and the
    export's constraints among those it names as failed."""
    # The failed constraints come with the result only when asked for.
    answer = slvs.solve_sketch(FREE, failed)
    flags, bad = answer if isinstance(answer, tuple) else (answer, [])
    names = sorted({b.tags[h] for h in bad if h in b.tags})
    return RESULTS.get(flags["result"], str(flags["result"])), flags["dof"], names


# ── the judge, as tools/vs-planegcs/compare.py has it ───────────────────────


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
        elif k in ("Parallel", "Perpendicular"):
            u, v = unit(c["l1"]), unit(c["l2"])
            cross, dot = u[0] * v[1] - u[1] * v[0], u[0] * v[0] + u[1] * v[1]
            out.append(cross if k == "Parallel" else dot)
    return out


def size_of(geometry: list[list[float]]) -> float:
    return max([1.0] + [abs(v) for p in geometry for v in p])


def met(case: dict, geometry: list[list[float]]) -> bool:
    r = residuals(case, geometry)
    if not all(math.isfinite(v) for v in r):
        return False
    return max([0.0] + [abs(v) for v in r]) <= JUDGE * size_of(geometry)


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


def same(case: dict, a: list[list[float]], b: list[list[float]]) -> bool:
    tolerance = SAME.get(case["family"], SAME_ELSE)
    return apart(case, a, b) <= tolerance * size_of(a)


def drawn(case: dict) -> list[list[float]]:
    return [list(e["params"]) for e in case["entities"]]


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


# ── each solver ─────────────────────────────────────────────────────────────


def gcs_doc(doc: dict, params: list[list[float]] | None) -> str:
    """The case's document, its entities at `params` where given."""
    if params is not None:
        sketch = doc["model"]["sketch"]
        sketch = {**sketch, "params": list(sketch["params"])}
        for e, p in zip(sketch["entities"], params):
            sketch["params"][e["param_start"] : e["param_start"] + len(p)] = p
        doc = {**doc, "model": {**doc["model"], "sketch": sketch}}
    return json.dumps(doc)


def by_gcs(case: dict, doc: dict, repeats: int, params=None) -> dict:
    text = gcs_doc(doc, params)
    times = []
    for _ in range(repeats):
        sk = gcs.Sketch.from_json(text)
        t = time.perf_counter()
        result = sk.solve()
        times.append(time.perf_counter() - t)
    geometry = [sk.entity_params(k) for k in range(len(case["entities"]))]
    return {"says": result["converged"], "met": met(case, geometry), "time": statistics.median(times), "geometry": geometry}


def by_solvespace(case: dict, repeats: int, params=None) -> dict:
    times = []
    for _ in range(repeats):
        b = build_solvespace(case, params)
        t = time.perf_counter()
        said, _, _ = solve_solvespace(b, False)
        times.append(time.perf_counter() - t)
    geometry = read_solvespace(b)
    return {
        "says": said in ("Okay", "RedundantOkay"),
        "status": said,
        "met": met(case, geometry),
        "time": statistics.median(times),
        "geometry": geometry,
    }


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
        "minimal": [sorted(c["constraints"]) for c in sk.conflicts()] if d["conflicting"] else [],
    }
    times = []
    for _ in range(repeats):
        b = build_solvespace(case)
        t = time.perf_counter()
        said, dof, named = solve_solvespace(b, True)
        times.append(time.perf_counter() - t)
    theirs = {
        "said": said,
        "dof": dof,
        "conflicting": named if said == "Inconsistent" else [],
        "redundant": named if said == "RedundantOkay" else [],
        "time": statistics.median(times),
    }
    return ours, theirs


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
    return {"entities": entities, "constraints": constraints, "family": "grid"}


def grid_gcs(case: dict) -> gcs.Sketch:
    sk = gcs.Sketch()
    for e in case["entities"]:
        sk.add_point(*e["params"])
    for c in case["constraints"]:
        p = lambda ref: {"Point": ref[0]}  # noqa: E731
        k = c["kind"]
        if k == "Fixed":
            sk.add_constraint({k: {"point": p(c["point"]), "x": c["x"], "y": c["y"]}})
        else:
            sk.add_constraint({k: {"p1": p(c["p1"]), "p2": p(c["p2"]), "distance": c["value"]}})
    return sk


# ── 3D sketches ─────────────────────────────────────────────────────────────

# The families of the 3D corpus SolveSpace's library can say all of: points,
# lines and held planes, with distances, projected distances, a point on or
# off a plane, a mirror in one, an angle between lines and a line along a
# direction. (Not ranges, variables, priorities, workplanes that move, copies
# and the curved surfaces and curves: SolveSpace has none of those.)
SPACE_FAMILIES = ("tetra", "angle", "line-dir", "plane-point", "mirror")
SIZES = {"SpacePoint": 3, "SpaceLine": 6, "Plane": 4}
FREE_3D = slvs.E_FREE_IN_3D


def unit3(v):
    n = math.sqrt(sum(x * x for x in v)) or 1.0
    return [x / n for x in v]


def cross3(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def dot3(a, b):
    return sum(x * y for x, y in zip(a, b))


def sub3(a, b):
    return [x - y for x, y in zip(a, b)]


class Built3:
    def __init__(self) -> None:
        self.entities: list[tuple[str, int, dict]] = []
        self.tags: dict[int, int] = {}


def build_space(sk: dict, params: list[float] | None = None) -> Built3:
    """A 3D sketch for SolveSpace, at `params` or where it is drawn."""
    slvs.clear_sketch()
    b = Built3()
    at = params if params is not None else sk["params"]
    flags = sk["fixed"]
    origin = slvs.add_point_3d(HELD, 0.0, 0.0, 0.0)
    planes = {}
    for e in sk["entities"]:
        kind, start = e["kind"], e["param_start"]
        if kind not in SIZES:
            raise Unsupported(f"3D entity {kind}")
        n = SIZES[kind]
        held_here = flags[start : start + n]
        if any(held_here) and not all(held_here):
            raise Unsupported("a 3D entity held in part")
        group = HELD if all(held_here) else FREE
        p = at[start : start + n]
        if kind == "SpacePoint":
            b.entities.append((kind, start, {"p": slvs.add_point_3d(group, *p)}))
        elif kind == "SpaceLine":
            a = slvs.add_point_3d(group, *p[:3])
            c = slvs.add_point_3d(group, *p[3:])
            b.entities.append((kind, start, {"a": a, "b": c, "line": slvs.add_line_3d(group, a, c)}))
        else:
            if group != HELD:
                raise Unsupported("a plane that moves")
            normal, offset = list(p[:3]), p[3]
            length = math.sqrt(dot3(normal, normal))
            n_hat = [x / length for x in normal]
            through = [x * offset / length for x in n_hat]
            other = [1.0, 0.0, 0.0] if abs(n_hat[0]) < 0.9 else [0.0, 1.0, 0.0]
            u = unit3(cross3(other, n_hat))
            v = cross3(n_hat, u)
            q = slvs.make_quaternion(*u, *v)
            wp = slvs.add_workplane(HELD, slvs.add_point_3d(HELD, *through), slvs.add_normal_3d(HELD, *q))
            planes[len(b.entities)] = (wp, n_hat, offset / length)
            b.entities.append((kind, start, {"wp": wp}))

    def point(ref: dict):
        (which, entity), = ref.items()
        kind, _, ids = b.entities[entity]
        key = {("Point", "SpacePoint"): "p", ("LineStart", "SpaceLine"): "a", ("LineEnd", "SpaceLine"): "b"}.get((which, kind))
        if key is None:
            raise Unsupported(f"3D point {which} of a {kind}")
        return ids[key]

    def drawn_at(ref: dict) -> list[float]:
        (which, entity), = ref.items()
        start = sk["entities"][entity]["param_start"] + (3 if which == "LineEnd" else 0)
        return list(sk["params"][start : start + 3])

    def along(d: list[float]):
        tip = slvs.add_point_3d(HELD, *unit3(d))
        return slvs.add_line_3d(HELD, origin, tip)

    for index, c in enumerate(sk["constraints"]):
        (kind, body), = c.items()
        if kind == "Fixed":
            there = slvs.add_point_3d(HELD, body["x"], body["y"], body["z"])
            made = slvs.coincident(FREE, point(body["point"]), there, FREE_3D)
        elif kind == "PointDistance":
            made = slvs.distance(FREE, point(body["p1"]), point(body["p2"]), body["distance"], FREE_3D)
        elif kind == "LineLength":
            ids = b.entities[body["line"]][2]
            made = slvs.distance(FREE, ids["a"], ids["b"], body["length"], FREE_3D)
        elif kind == "AngleLineLine":
            l1, l2 = b.entities[body["l1"]][2]["line"], b.entities[body["l2"]][2]["line"]
            made = slvs.add_constraint(FREE, T.ANGLE, FREE_3D, math.degrees(body["angle_rad"]), entityA=l1, entityB=l2)
        elif kind == "PointOnPlane":
            wp = planes[body["plane"]][0]
            made = slvs.add_constraint(FREE, T.PT_IN_PLANE, FREE_3D, 0.0, ptA=point(body["point"]), entityA=wp)
        elif kind == "PointPlaneDistance":
            # gcs's distance is either side; SolveSpace's has a sign: the side
            # the point is drawn on.
            wp, n_hat, offset = planes[body["plane"]]
            side = 1.0 if dot3(n_hat, drawn_at(body["point"])) - offset >= 0.0 else -1.0
            made = slvs.add_constraint(
                FREE, T.PT_PLANE_DISTANCE, FREE_3D, side * body["distance"], ptA=point(body["point"]), entityA=wp
            )
        elif kind == "PointDistanceAlongDir":
            ref = along([body["dx"], body["dy"], body["dz"]])
            made = slvs.add_constraint(
                FREE, T.PROJ_PT_DISTANCE, FREE_3D, body["distance"], ptA=point(body["p1"]), ptB=point(body["p2"]), entityA=ref
            )
        elif kind == "SymmetricPlane":
            wp = planes[body["plane"]][0]
            made = slvs.add_constraint(FREE, T.SYMMETRIC, FREE_3D, 0.0, ptA=point(body["p1"]), ptB=point(body["p2"]), entityA=wp)
        elif kind == "LineParallelToDir":
            line = b.entities[body["line"]][2]["line"]
            ref = along([body["dx"], body["dy"], body["dz"]])
            made = slvs.add_constraint(FREE, T.PARALLEL, FREE_3D, 0.0, entityA=line, entityB=ref)
        else:
            raise Unsupported(f"3D constraint {kind}")
        b.tags[int(made["h"])] = index
    return b


def read_space(sk: dict, b: Built3) -> list[float]:
    out = list(sk["params"])

    def xyz(p: dict) -> list[float]:
        return [value(h) for h in p["param"][:3]]

    for kind, start, ids in b.entities:
        if kind == "SpacePoint":
            out[start : start + 3] = xyz(ids["p"])
        elif kind == "SpaceLine":
            out[start : start + 6] = xyz(ids["a"]) + xyz(ids["b"])
    return out


def space_residuals(sk: dict, params: list[float]) -> list[float]:
    """Every constraint of the 3D sketch at `params`, as gcs defines it."""
    entities = sk["entities"]

    def at(ref: dict) -> list[float]:
        (which, entity), = ref.items()
        start = entities[entity]["param_start"] + (3 if which == "LineEnd" else 0)
        return params[start : start + 3]

    def line(e: int) -> list[float]:
        s = entities[e]["param_start"]
        return sub3(params[s + 3 : s + 6], params[s : s + 3])

    def plane(e: int) -> tuple[list[float], float]:
        s = entities[e]["param_start"]
        return params[s : s + 3], params[s + 3]

    out = []
    for c in sk["constraints"]:
        (kind, body), = c.items()
        if kind == "Fixed":
            out += sub3(at(body["point"]), [body["x"], body["y"], body["z"]])
        elif kind == "PointDistance":
            d = sub3(at(body["p1"]), at(body["p2"]))
            out.append(math.sqrt(dot3(d, d)) - body["distance"])
        elif kind == "LineLength":
            d = line(body["line"])
            out.append(math.sqrt(dot3(d, d)) - body["length"])
        elif kind == "AngleLineLine":
            a, b = unit3(line(body["l1"])), unit3(line(body["l2"]))
            out.append(math.cos(body["angle_rad"]) - max(-1.0, min(1.0, dot3(a, b))))
        elif kind == "PointOnPlane":
            n, d = plane(body["plane"])
            out.append(dot3(n, at(body["point"])) - d)
        elif kind == "PointPlaneDistance":
            n, d = plane(body["plane"])
            out.append(abs((dot3(n, at(body["point"])) - d) / math.sqrt(dot3(n, n))) - body["distance"])
        elif kind == "PointDistanceAlongDir":
            u = unit3([body["dx"], body["dy"], body["dz"]])
            out.append(dot3(sub3(at(body["p1"]), at(body["p2"])), u) - body["distance"])
        elif kind == "SymmetricPlane":
            n, d = plane(body["plane"])
            length = math.sqrt(dot3(n, n))
            across = (dot3(n, at(body["p1"])) - d) / length
            out += [q - p + x * 2.0 * across / length for p, q, x in zip(at(body["p1"]), at(body["p2"]), n)]
        elif kind == "LineParallelToDir":
            u = unit3(line(body["line"]))
            out += cross3(u, unit3([body["dx"], body["dy"], body["dz"]]))
    return out


def space_met(sk: dict, params: list[float]) -> bool:
    r = space_residuals(sk, params)
    size = max([1.0] + [abs(v) for v in params])
    return all(math.isfinite(v) for v in r) and max([0.0] + [abs(v) for v in r]) <= JUDGE * size


def space_same(a: list[float], b: list[float]) -> bool:
    size = max([1.0] + [abs(v) for v in a])
    return max(abs(x - y) for x, y in zip(a, b)) <= SAME_ELSE * size


def space_doc(doc: dict, params: list[float] | None) -> str:
    if params is None:
        return json.dumps(doc)
    sketch = {**doc["model"]["sketch"], "params": list(params)}
    return json.dumps({**doc, "model": {**doc["model"], "sketch": sketch}})


def space_by_gcs(doc: dict, repeats: int, params=None) -> dict:
    sk = doc["model"]["sketch"]
    text = space_doc(doc, params)
    times = []
    for _ in range(repeats):
        model = gcs.SpaceSketch.from_json(text)
        t = time.perf_counter()
        result = model.solve()
        times.append(time.perf_counter() - t)
    got = model.params()
    return {"says": result["converged"], "met": space_met(sk, got), "time": statistics.median(times), "params": got}


def space_by_solvespace(doc: dict, repeats: int, params=None) -> dict:
    sk = doc["model"]["sketch"]
    times = []
    for _ in range(repeats):
        b = build_space(sk, params)
        t = time.perf_counter()
        said, _, _ = solve_solvespace(b, False)
        times.append(time.perf_counter() - t)
    got = read_space(sk, b)
    return {"says": said in ("Okay", "RedundantOkay"), "status": said, "met": space_met(sk, got), "time": statistics.median(times), "params": got}


def space_drawn_off(sk: dict, rng: random.Random, amount: float) -> list[float]:
    return [v if h else v + amount * (2 * rng.random() - 1) for v, h in zip(sk["params"], sk["fixed"])]


def truss(n: int) -> tuple[list[list[float]], list[tuple[int, int, float]]]:
    """n points along a three-fold helix, each held by its distances to the
    three before it (a chain of tetrahedra, rigid), the first three held;
    drawn a little off."""
    exact = [[0.5 * k, math.cos(2 * math.pi * k / 3), math.sin(2 * math.pi * k / 3)] for k in range(n)]
    bars = []
    for k in range(3, n):
        for j in (k - 1, k - 2, k - 3):
            d = sub3(exact[k], exact[j])
            bars.append((k, j, math.sqrt(dot3(d, d))))
    drawn_points = [
        p if k < 3 else [x + 0.06 * (((k * 7 + i * 13) % 11) / 11 - 0.5) for i, x in enumerate(p)]
        for k, p in enumerate(exact)
    ]
    return drawn_points, bars


def space_run(space_dir: Path, repeats: int) -> None:
    manifest = json.loads((space_dir / "manifest.json").read_text(encoding="utf-8"))
    cases = manifest["cases"] if isinstance(manifest, dict) else manifest
    skipped: Counter = Counter()
    solved = defaultdict(Counter)
    told = defaultdict(Counter)
    notes = []
    times = defaultdict(lambda: [0, 0.0, 0.0])
    ratios = []
    far = defaultdict(Counter)
    rng = random.Random(SEED)
    for case in cases:
        name, expect, family = case["id"], case["expect"], case["family"]
        if family not in SPACE_FAMILIES:
            skipped[f"family {family}"] += 1
            continue
        doc = json.loads((space_dir / f"{name}.json").read_text(encoding="utf-8"))
        sk = doc["model"]["sketch"]
        try:
            build_space(sk)
        except Unsupported as why:
            skipped[str(why)] += 1
            continue
        g = space_by_gcs(doc, repeats)
        s = space_by_solvespace(doc, repeats)
        row = solved[expect]
        row["cases"] += 1
        row["gcs"] += g["met"]
        row["SolveSpace"] += s["met"]
        row["gcs says"] += g["says"]
        row["SolveSpace says"] += s["says"]
        if g["met"] != s["met"] or g["says"] != g["met"] or s["says"] != s["met"]:
            notes.append(f"{name}: gcs met {g['met']} says {g['says']}; SolveSpace met {s['met']} says {s['status']}")
        if g["met"] and s["met"] and expect != "under":
            row["same solution"] += space_same(g["params"], s["params"])
        model = gcs.SpaceSketch.from_json(json.dumps(doc))
        d = model.diagnose()
        b = build_space(sk)
        said, dof, named = solve_solvespace(b, True)
        t = told[expect]
        t["cases"] += 1
        t["dof same"] += d["dof"] == dof
        t["gcs conflict"] += bool(d["conflicting"])
        t["SolveSpace conflict"] += said == "Inconsistent"
        t["gcs redundant"] += bool(d["redundant"] or d["partially_redundant"])
        t["SolveSpace redundant"] += said == "RedundantOkay"
        if expect != "conflict" and d["dof"] != dof:
            notes.append(f"{name}: dof gcs {d['dof']}, SolveSpace {dof} ({said})")
        if g["met"] and s["met"]:
            tm = times[family]
            tm[0] += 1
            tm[1] += g["time"] * 1e3
            tm[2] += s["time"] * 1e3
            ratios.append(s["time"] / g["time"])
        if expect == "solve" and g["met"] and s["met"]:
            for amount in AMOUNTS:
                for _ in range(TRIES):
                    start = space_drawn_off(sk, rng, amount)
                    fg, fs = space_by_gcs(doc, 1, start), space_by_solvespace(doc, 1, start)
                    f = far[amount]
                    f["starts"] += 1
                    f["gcs solved"] += fg["met"]
                    f["gcs back"] += fg["met"] and space_same(g["params"], fg["params"])
                    f["SolveSpace solved"] += fs["met"]
                    f["SolveSpace back"] += fs["met"] and space_same(s["params"], fs["params"])

    print(f"\n3D: the families SolveSpace can say ({', '.join(SPACE_FAMILIES)}); left out: {sum(skipped.values())}")
    for why, n in sorted(skipped.items()):
        print(f"  {n:>4}  {why}")
    print("3D solved, by the judge (expect: cases | gcs | SolveSpace | the same solution   says gcs | SolveSpace)")
    for expect in sorted(solved):
        r = solved[expect]
        print(
            f"  {expect:<10} {r['cases']:>4} | {r['gcs']:>4} | {r['SolveSpace']:>4} | {r['same solution']:>4}"
            f"   says {r['gcs says']:>4} | {r['SolveSpace says']:>4}"
        )
    print("3D diagnosis as drawn (expect: cases | same dof | conflict gcs, SolveSpace | redundant gcs, SolveSpace)")
    for expect in sorted(told):
        t = told[expect]
        print(
            f"  {expect:<10} {t['cases']:>4} | {t['dof same']:>4} | {t['gcs conflict']:>4} {t['SolveSpace conflict']:>4} | "
            f"{t['gcs redundant']:>4} {t['SolveSpace redundant']:>4}"
        )
    print("3D cold solve, both solved (family: cases | gcs ms | SolveSpace ms; summed)")
    for family in sorted(times):
        n, sg, ss = times[family]
        print(f"  {family:<16} {n:>4} | {sg:>9.3f} {ss:>10.3f}")
    if ratios:
        ratios.sort()
        geo = math.exp(sum(math.log(r) for r in ratios) / len(ratios))
        print(f"  SolveSpace / gcs per case: geometric mean {geo:.2f}, median {ratios[len(ratios) // 2]:.2f}, from {ratios[0]:.2f} to {ratios[-1]:.2f}")
    print("3D drawn off and solved again (amount: starts | gcs solved, back | SolveSpace solved, back)")
    for amount in AMOUNTS:
        f = far[amount]
        print(f"  {amount:>4}: {f['starts']:>5} | {f['gcs solved']:>5} {f['gcs back']:>5} | {f['SolveSpace solved']:>5} {f['SolveSpace back']:>5}")
    print(f"3D notes: {len(notes)}")
    for note in notes:
        print(f"  {note}")

    print("\na truss of tetrahedra in 3D (points: parameters | gcs ms solved | SolveSpace ms solved (what it says))", flush=True)
    for n in (20, 80, 260, 700, 1000):
        drawn_points, bars = truss(n)
        gt, st = [], []
        for _ in range(repeats if n <= 80 else 1):
            model = gcs.SpaceSketch()
            for k, p in enumerate(drawn_points):
                model.add_point(tuple(p))
                if k < 3:
                    model.fix_entity(k)
            for k, j, d in bars:
                model.add_constraint({"PointDistance": {"p1": {"Point": k}, "p2": {"Point": j}, "distance": d}})
            t = time.perf_counter()
            gr = model.solve()
            gt.append(time.perf_counter() - t)
            slvs.clear_sketch()
            handles = [slvs.add_point_3d(HELD if k < 3 else FREE, *p) for k, p in enumerate(drawn_points)]
            for k, j, d in bars:
                slvs.distance(FREE, handles[k], handles[j], d, FREE_3D)
            t = time.perf_counter()
            answer = slvs.solve_sketch(FREE, False)
            st.append(time.perf_counter() - t)
            flags = answer[0] if isinstance(answer, tuple) else answer
            said = RESULTS.get(flags["result"], str(flags["result"]))
            got = [[value(h) for h in handles[k]["param"][:3]] for k in range(n)]
            sm = all(
                abs(math.sqrt(dot3(sub3(got[k], got[j]), sub3(got[k], got[j]))) - d) <= JUDGE * 1e3 for k, j, d in bars
            )
        ms = lambda xs: statistics.median(xs) * 1e3  # noqa: E731
        print(f"  {n:>5}: {3 * (n - 3):>5} | {ms(gt):>9.2f} {gr['converged']} | {ms(st):>10.2f} {sm} ({said})", flush=True)


# ── the run ─────────────────────────────────────────────────────────────────


def main() -> None:
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    docs = Path(args[0])
    repeats = int(args[1]) if len(args) > 1 else 5
    largest = int(sys.argv[sys.argv.index("--grid") + 1]) if "--grid" in sys.argv else 50
    export = Path(__file__).resolve().parents[2] / "tests" / "corpus" / "planegcs_export.json"
    corpus = json.loads(export.read_text(encoding="utf-8"))
    if "--space-only" in sys.argv:
        corpus["cases"], largest = [], 0

    skipped: Counter = Counter()
    solved = defaultdict(Counter)
    told = defaultdict(Counter)
    notes = []
    times = defaultdict(lambda: [0, 0.0, 0.0, 0.0, 0.0])
    ratios, diagnosis_ratios = [], []
    far = defaultdict(Counter)
    far_families = defaultdict(Counter)
    print(f"gcs (this tree) and SolveSpace's library (slvs 3.3) on {export.name}, {repeats} repeats, the median")
    rng = random.Random(SEED)
    for case in corpus["cases"]:
        name, expect = case["id"], case["expect"]
        try:
            build_solvespace(case)
        except Unsupported as why:
            skipped[str(why)] += 1
            continue
        doc = json.loads((docs / f"{name}.json").read_text(encoding="utf-8"))
        ours, theirs = diagnoses(case, doc, repeats)
        g = by_gcs(case, doc, repeats)
        s = by_solvespace(case, repeats)
        row = solved[expect]
        row["cases"] += 1
        row["gcs"] += g["met"]
        row["gcs says"] += g["says"]
        row["SolveSpace"] += s["met"]
        row["SolveSpace says"] += s["says"]
        if g["says"] != g["met"] or s["says"] != s["met"] or g["met"] != s["met"]:
            notes.append(
                f"{name} ({expect}): gcs met {g['met']}, says {g['says']}; "
                f"SolveSpace met {s['met']}, says {s['status']}"
            )
        if g["met"] and s["met"] and expect != "under":
            if same(case, g["geometry"], s["geometry"]):
                row["same solution"] += 1
            else:
                here = drawn(case)
                nearer = "gcs" if apart(case, here, g["geometry"]) < apart(case, here, s["geometry"]) else "SolveSpace"
                row[f"{nearer} nearer the drawing"] += 1
                notes.append(f"{name} ({expect}): another solution; {nearer}'s is nearer the drawing")
        t = told[expect]
        t["cases"] += 1
        t["dof same"] += ours["dof"] == theirs["dof"]
        t["gcs conflict"] += bool(ours["conflicting"])
        t["SolveSpace conflict"] += theirs["said"] == "Inconsistent"
        t["gcs redundant"] += bool(ours["redundant"])
        t["SolveSpace redundant"] += theirs["said"] == "RedundantOkay"
        if expect == "conflict":
            theirs_set = set(theirs["conflicting"])
            minimal = [set(m) for m in ours["minimal"]]
            if any(m == theirs_set for m in minimal):
                t["SolveSpace names a least set"] += 1
            elif any(m < theirs_set for m in minimal):
                t["SolveSpace names more"] += 1
            elif any(theirs_set < m for m in minimal):
                t["SolveSpace names part of one"] += 1
            else:
                t["SolveSpace names another"] += 1
            t["SolveSpace named"] += len(theirs_set)
            t["gcs least"] += min((len(m) for m in minimal), default=0)
        if expect != "conflict" and ours["dof"] != theirs["dof"]:
            notes.append(f"{name} ({expect}): dof gcs {ours['dof']}, SolveSpace {theirs['dof']} ({theirs['said']})")
        if g["met"] and s["met"]:
            tm = times[case["family"]]
            tm[0] += 1
            tm[1] += g["time"] * 1e3
            tm[2] += s["time"] * 1e3
            tm[3] += ours["time"] * 1e3
            tm[4] += theirs["time"] * 1e3
            ratios.append(s["time"] / g["time"])
            diagnosis_ratios.append(theirs["time"] / ours["time"])
        if expect == "solve" and g["met"] and s["met"]:
            for amount in AMOUNTS:
                for _ in range(TRIES):
                    start = drawn_off(case, rng, amount)
                    fg = by_gcs(case, doc, 1, start)
                    fs = by_solvespace(case, 1, start)
                    f = far[amount]
                    f["starts"] += 1
                    f["gcs solved"] += fg["met"]
                    f["gcs back"] += fg["met"] and same(case, g["geometry"], fg["geometry"])
                    f["SolveSpace solved"] += fs["met"]
                    f["SolveSpace back"] += fs["met"] and same(case, s["geometry"], fs["geometry"])
                    if amount == AMOUNTS[-1]:
                        family = far_families[case["family"]]
                        family["starts"] += 1
                        family["gcs back"] += fg["met"] and same(case, g["geometry"], fg["geometry"])
                        family["SolveSpace back"] += fs["met"] and same(case, s["geometry"], fs["geometry"])

    print(f"\nnot built for SolveSpace: {sum(skipped.values())}")
    for why, n in sorted(skipped.items()):
        print(f"  {n:>4}  {why}")
    print(
        "\nsolved, by the judge (expect: cases | gcs | SolveSpace | both the same solution |"
        " another, gcs's nearer the drawing | SolveSpace's nearer)"
        "\n  and what each says (gcs converged | SolveSpace Okay or RedundantOkay)"
    )
    for expect in sorted(solved):
        r = solved[expect]
        print(
            f"  {expect:<10} {r['cases']:>4} | {r['gcs']:>4} | {r['SolveSpace']:>4} | "
            f"{r['same solution']:>4} | {r['gcs nearer the drawing']:>3} | {r['SolveSpace nearer the drawing']:>3}"
            f"   says {r['gcs says']:>4} | {r['SolveSpace says']:>4}"
        )
    print("\ndiagnosis as drawn (expect: cases | same dof | conflict gcs, SolveSpace | redundant gcs, SolveSpace)")
    for expect in sorted(told):
        t = told[expect]
        print(
            f"  {expect:<10} {t['cases']:>4} | {t['dof same']:>4} | {t['gcs conflict']:>4} {t['SolveSpace conflict']:>4} | "
            f"{t['gcs redundant']:>4} {t['SolveSpace redundant']:>4}"
        )
    t = told["conflict"]
    print(
        f"  what SolveSpace names in a conflict, against gcs's least sets: the same {t['SolveSpace names a least set']},"
        f" more {t['SolveSpace names more']}, part of one {t['SolveSpace names part of one']},"
        f" another {t['SolveSpace names another']}; {t['SolveSpace named']} constraints named in all,"
        f" the least sets {t['gcs least']}"
    )
    print("\ncold solve and diagnosis, both solved (family: cases | solve gcs ms, SolveSpace ms | diagnose gcs ms, SolveSpace ms; summed)")
    for family in sorted(times):
        n, sg, ss, dg, ds = times[family]
        print(f"  {family:<16} {n:>4} | {sg:>9.3f} {ss:>10.3f} | {dg:>9.3f} {ds:>10.3f}")
    for label, rs in (("solve", ratios), ("diagnose", diagnosis_ratios)):
        if rs:
            rs.sort()
            geo = math.exp(sum(math.log(r) for r in rs) / len(rs))
            print(
                f"  {label}, SolveSpace / gcs per case: geometric mean {geo:.2f}, median {rs[len(rs) // 2]:.2f},"
                f" from {rs[0]:.2f} to {rs[-1]:.2f}"
            )
    print(
        "\ndrawn off and solved again, the cases to solve, each back where its own solve from the drawing came out"
        "\n  (amount: starts | gcs solved, back | SolveSpace solved, back)"
    )
    for amount in AMOUNTS:
        f = far[amount]
        print(
            f"  {amount:>4}: {f['starts']:>5} | {f['gcs solved']:>5} {f['gcs back']:>5} | "
            f"{f['SolveSpace solved']:>5} {f['SolveSpace back']:>5}"
        )
    print(f"  by family, drawn off by {AMOUNTS[-1]} (family: starts | gcs back | SolveSpace back)")
    for family in sorted(far_families):
        f = far_families[family]
        print(f"    {family:<16} {f['starts']:>4} | {f['gcs back']:>4} | {f['SolveSpace back']:>4}")
    print(f"\nnotes: {len(notes)}")
    for note in notes:
        print(f"  {note}")

    print(
        "\na tightly coupled grid (n: parameters | gcs ms solved | SolveSpace ms solved (what it says) |"
        " diagnose gcs ms, SolveSpace ms)",
        flush=True,
    )
    for n in (10, 20, 30, 40, 50):
        if n > largest:
            break
        case = grid(n)
        gt, st, dg, ds = [], [], [], []
        for _ in range(repeats if n <= 20 else 1):
            sk = grid_gcs(case)
            t = time.perf_counter()
            gr = sk.solve()
            gt.append(time.perf_counter() - t)
            t = time.perf_counter()
            sk.diagnose()
            dg.append(time.perf_counter() - t)
            b = build_solvespace(case)
            t = time.perf_counter()
            said, _, _ = solve_solvespace(b, False)
            st.append(time.perf_counter() - t)
            sm = met(case, read_solvespace(b))
            b = build_solvespace(case)
            t = time.perf_counter()
            solve_solvespace(b, True)
            ds.append(time.perf_counter() - t)
        ms = lambda xs: statistics.median(xs) * 1e3  # noqa: E731
        print(
            f"  {n:>3}: {2 * n * n:>5} | {ms(gt):>9.2f} {gr['converged']} | {ms(st):>10.2f} {sm} ({said}) | "
            f"{ms(dg):>9.2f} {ms(ds):>10.2f}",
            flush=True,
        )


    space = docs.parent / "space"
    if (space / "manifest.json").exists():
        space_run(space, repeats)


if __name__ == "__main__":
    main()
