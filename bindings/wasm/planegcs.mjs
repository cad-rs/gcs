// A sketch of planegcs, as @salusoft89/planegcs (FreeCAD's PlaneGCS built
// for the web) takes it, as a request of gcs: what a host that pushes
// planegcs primitives needs to move to gcs, and the worked form of the table
// in docs/FROM_PLANEGCS.md.
//
//     import { request } from "./pkg/gcs_wasm.js";
//     import { fromPlanegcs, applySolution, idOf } from "./planegcs.mjs";
//
//     const { edits, skipped } = fromPlanegcs(primitives);
//     const answer = JSON.parse(request(JSON.stringify({
//       format: "gcs", version: 1, request: "edit",
//       edits: [...edits, { edit: "solve" }] })));
//     const solved = applySolution(primitives, answer.model);
//
// Every geometry is an entity of gcs named by its planegcs id, and every
// planegcs point a point of gcs: a line, a circle or an arc has its own ends
// and centre in gcs, made coincident with the planegcs points it names. A
// constraint becomes one or more of gcs, the first named by the planegcs id,
// the others and any helper geometry by the id, a tilde and more
// (`idOf(name)` gives the planegcs id back, of anything a diagnosis names).
// What gcs has nothing for is left out and listed in `skipped`, with why.
//
// Only the JSON shape of planegcs is read here: nothing of planegcs is in
// this file or needed to run it.

const TAU = 2 * Math.PI;

/** The planegcs id a name of gcs made by `fromPlanegcs` stands for. */
export function idOf(name) {
  const at = String(name).indexOf("~");
  return at < 0 ? String(name) : String(name).slice(0, at);
}

/**
 * The edits of a gcs request that build `primitives` (planegcs's geometry,
 * constraints and params, as `push_primitives_and_params` takes them).
 * Returns `{ edits, skipped }`: `skipped` is `[{ id, type, why }]`, of what
 * is not translated.
 */
export function fromPlanegcs(primitives) {
  const byId = new Map();
  const params = new Map();
  for (const p of primitives) {
    if (p.type === "param") params.set(p.name, p.value);
    else byId.set(p.id, p);
  }
  const edits = [];
  const skipped = [];
  const kind = (id) => byId.get(id)?.type;
  const xy = (id) => [byId.get(id).x, byId.get(id).y];
  const pt = (id) => ({ Point: id });

  // ── Variables: a value that names a param of the sketch ──────────────────
  const variables = new Map();
  // The value of a field, and what to do once the constraint is in: a number
  // as it is, a param's name as the variable of that name (made the first
  // time), an object param not at all. planegcs holds its params: the
  // variable is held at its value by a constraint of the same name, so that
  // `set_sketch_param(name, value)` is a `set_value` of it.
  function value(v) {
    if (typeof v === "number") return { number: v };
    if (typeof v === "string" && params.has(v)) {
      if (!variables.has(v)) {
        const name = fresh(v);
        variables.set(v, name);
        edits.push({ edit: "add_variable", name, value: params.get(v) });
        constrain(name, { VariableValue: { variable: name, value: params.get(v) } });
      }
      return { number: params.get(v), variable: variables.get(v) };
    }
    return null;
  }

  // ── Naming ───────────────────────────────────────────────────────────────
  const used = new Set();
  function fresh(base) {
    let name = base;
    for (let k = 2; used.has(name); k++) name = `${base}${k}`;
    used.add(name);
    return name;
  }
  // The constraints of one planegcs constraint, named `id`, `id~2`, …
  function namer(id) {
    let k = 0;
    return () => (++k === 1 ? fresh(id) : fresh(`${id}~${k}`));
  }
  function constrain(name, constraint, expression) {
    edits.push({ edit: "constrain", name, constraint });
    if (expression !== undefined) edits.push({ edit: "set_expression", constraint: name, expression });
  }
  // The expression of a dimension that follows the variable `v` (its value
  // negated, `sign` -1; and `add` added).
  function following(v, { sign = 1, add = 0 } = {}) {
    if (v?.variable === undefined) return undefined;
    let e = { Variable: v.variable };
    if (sign < 0) e = { Combine: ["Multiply", { Number: -1 }, e] };
    if (add !== 0) e = { Combine: ["Add", e, { Number: add }] };
    return e;
  }

  // ── Geometry ─────────────────────────────────────────────────────────────
  // What gcs needs that is not there: the origin, a line through two points,
  // a point opposite another, a contact of a curve at a point.
  let origin = null;
  function theOrigin() {
    if (origin === null) {
      origin = fresh("~origin");
      edits.push({ edit: "add_point", name: origin, x: 0, y: 0 });
      edits.push({ edit: "construction", entity: origin });
      edits.push({ edit: "fix", entity: origin });
    }
    return origin;
  }
  const through = new Map();
  function lineThrough(a, b, owner) {
    const key = `${a}\u0000${b}`;
    if (!through.has(key)) {
      const name = fresh(`${owner}~line`);
      const [x1, y1] = xy(a);
      const [x2, y2] = xy(b);
      edits.push({ edit: "add_line", name, x1, y1, x2, y2 });
      edits.push({ edit: "construction", entity: name });
      constrain(fresh(`${name}~start`), { Coincident: [{ LineStart: name }, pt(a)] });
      constrain(fresh(`${name}~end`), { Coincident: [{ LineEnd: name }, pt(b)] });
      through.set(key, name);
    }
    return through.get(key);
  }
  const opposite = new Map();
  // The point as far on the other side of the centre of `curve` as `of` is.
  function oppositeOf(curve, of, ref, at, owner) {
    const key = `${curve}\u0000${of}`;
    if (!opposite.has(key)) {
      const name = fresh(`${owner}~opposite`);
      edits.push({ edit: "add_point", name, x: at[0], y: at[1] });
      edits.push({ edit: "construction", entity: name });
      constrain(fresh(`${name}~about`), {
        SymmetricPoint: { p1: pt(name), p2: ref, about: { Center: curve } },
      });
      opposite.set(key, name);
    }
    return pt(opposite.get(key));
  }
  // A hyperbola's minor axis as FreeCAD has it: across the vertex, the minor
  // radius each way (gcs's MinorEnd is as far from the centre). Its ends are
  // points made for it: the one a quarter turn counter-clockwise from the
  // major axis, and the other.
  const minors = new Map();
  function hyperbolaMinor(h, owner) {
    if (!minors.has(h)) {
      const [plusAt, minusAt] = [axisEnd(byId, h, false), axisEnd(byId, h, false, true)];
      const [cx, cy] = xy(byId.get(h).c_id);
      // Halfway between the centre and the end: and so between gcs's two ends.
      const between = fresh(`${owner}~between`);
      edits.push({ edit: "add_point", name: between, x: (plusAt[0] + cx) / 2, y: (plusAt[1] + cy) / 2 });
      edits.push({ edit: "construction", entity: between });
      constrain(fresh(`${between}~is`), { SymmetricPoint: { p1: { MajorEnd: h }, p2: { MinorEnd: h }, about: pt(between) } });
      const plus = fresh(`${owner}~minor`);
      edits.push({ edit: "add_point", name: plus, x: plusAt[0], y: plusAt[1] });
      edits.push({ edit: "construction", entity: plus });
      constrain(fresh(`${plus}~is`), { SymmetricPoint: { p1: pt(plus), p2: { Center: h }, about: pt(between) } });
      const minus = fresh(`${owner}~minor`);
      edits.push({ edit: "add_point", name: minus, x: minusAt[0], y: minusAt[1] });
      edits.push({ edit: "construction", entity: minus });
      constrain(fresh(`${minus}~is`), { SymmetricPoint: { p1: pt(minus), p2: pt(plus), about: { MajorEnd: h } } });
      minors.set(h, [pt(plus), pt(minus)]);
    }
    return minors.get(h);
  }
  // Where a point that is not an end of a curve is on it: a contact of the
  // curve there, the point coincident with it. A point on a curve and an
  // angle at it share one.
  const contacts = new Map();
  function contactAt(curve, p, owner) {
    const key = `${curve}\u0000${p}`;
    if (!contacts.has(key)) {
      const name = fresh(`${owner}~on`);
      const [x, y] = xy(p);
      edits.push({ edit: "add_contact", name, curve, x, y });
      constrain(fresh(`${name}~at`), { Coincident: [{ OnCurve: name }, pt(p)] });
      contacts.set(key, name);
    }
    return { OnCurve: contacts.get(key) };
  }
  // A contact of the spline `b` held at planegcs's parameter `u` of it (gcs's
  // runs from 0 to 1 over the knots), and the point `p`, if any, on it.
  function heldOn(b, u, p, owner) {
    const g = byId.get(b);
    const [x, y] = splinePoint(g, g.pole_ids.map(xy), u);
    const name = fresh(`${owner}~at`);
    edits.push({ edit: "add_contact", name, curve: b, x, y });
    edits.push({ edit: "fix", entity: name });
    if (p !== undefined) constrain(fresh(`${name}~on`), { Coincident: [{ OnCurve: name }, pt(p)] });
    return { OnCurve: name };
  }
  // The point of `curve` that is `p`, for an angle or a tangency at it: an
  // end of it where `p` is one, any point of a line, else a contact.
  function pointOf(curve, p, owner) {
    const c = byId.get(curve);
    if (c.type === "line") return { LineStart: curve };
    if (c.start_id === p) return { ArcStart: curve };
    if (c.end_id === p) return { ArcEnd: curve };
    if (c.type === "bspline") {
      if (c.pole_ids[0] === p) return { SplineStart: curve };
      if (c.pole_ids[c.pole_ids.length - 1] === p) return { SplineEnd: curve };
    }
    return contactAt(curve, p, owner);
  }
  // Points that are an angle's on a curve, which a point-on-curve of the
  // same point and curve then takes as its own (not twice).
  const shared = new Set();
  for (const c of primitives) {
    if (c.type?.startsWith("angle_via_")) {
      shared.add(`${c.crv1_id}\u0000${c.p_id ?? c.p1_id}`);
      shared.add(`${c.crv2_id}\u0000${c.p_id ?? c.p2_id}`);
    }
  }

  const ends = (id, start, end) => {
    constrain(fresh(`${id}~start`), { Coincident: [start, pt(byId.get(id).start_id)] });
    constrain(fresh(`${id}~end`), { Coincident: [end, pt(byId.get(id).end_id)] });
  };
  const centre = (id, of) => constrain(fresh(`${id}~centre`), { Coincident: [{ Center: id }, pt(of)] });
  const focus = (id, of) => constrain(fresh(`${id}~focus`), { Coincident: [{ Focus: id }, pt(of)] });
  // An ellipse's or a hyperbola's major end, from its centre, its focus and
  // its minor radius (a² = c² ± b²).
  function majorEnd(g, hyperbola) {
    const [cx, cy] = xy(g.c_id);
    const [fx, fy] = xy(g.focus1_id);
    const c = Math.hypot(fx - cx, fy - cy);
    const a = Math.sqrt(hyperbola ? c * c - g.radmin * g.radmin : c * c + g.radmin * g.radmin);
    return [cx + (a * (fx - cx)) / c, cy + (a * (fy - cy)) / c];
  }
  const geometry = new Set();
  const skip = (p, why) => skipped.push({ id: p.id, type: p.type, why });

  for (const g of primitives) {
    const id = g.id;
    switch (g.type) {
      case "point":
        used.add(id);
        edits.push({ edit: "add_point", name: id, x: g.x, y: g.y });
        if (g.fixed) edits.push({ edit: "fix", entity: id });
        break;
      case "line": {
        used.add(id);
        const [x1, y1] = xy(g.p1_id);
        const [x2, y2] = xy(g.p2_id);
        edits.push({ edit: "add_line", name: id, x1, y1, x2, y2 });
        constrain(fresh(`${id}~start`), { Coincident: [{ LineStart: id }, pt(g.p1_id)] });
        constrain(fresh(`${id}~end`), { Coincident: [{ LineEnd: id }, pt(g.p2_id)] });
        break;
      }
      case "circle": {
        used.add(id);
        const [cx, cy] = xy(g.c_id);
        edits.push({ edit: "add_circle", name: id, cx, cy, r: g.radius });
        centre(id, g.c_id);
        break;
      }
      case "arc": {
        used.add(id);
        const [cx, cy] = xy(g.c_id);
        edits.push({
          edit: "add_arc", name: id, cx, cy, r: g.radius,
          start: g.start_angle, end: g.end_angle,
        });
        centre(id, g.c_id);
        ends(id, { ArcStart: id }, { ArcEnd: id });
        break;
      }
      case "ellipse":
      case "arc_of_ellipse": {
        used.add(id);
        const [cx, cy] = xy(g.c_id);
        const [mx, my] = majorEnd(g, false);
        if (g.type === "ellipse") {
          edits.push({ edit: "add_ellipse", name: id, cx, cy, mx, my, minor: g.radmin });
        } else {
          edits.push({
            edit: "add_ellipse_arc", name: id, cx, cy, mx, my, minor: g.radmin,
            start: g.start_angle, end: g.end_angle,
          });
        }
        centre(id, g.c_id);
        focus(id, g.focus1_id);
        if (g.type === "arc_of_ellipse") ends(id, { ArcStart: id }, { ArcEnd: id });
        break;
      }
      case "hyperbola":
      case "arc_of_hyperbola": {
        // gcs has pieces of a branch: a whole one is a piece of it, which a
        // point on it is not held to (a contact goes on past the ends).
        used.add(id);
        const [cx, cy] = xy(g.c_id);
        const [mx, my] = majorEnd(g, true);
        const whole = g.type === "hyperbola";
        edits.push({
          edit: "add_hyperbola_arc", name: id, cx, cy, mx, my, minor: g.radmin,
          start: whole ? -1 : g.start_angle, end: whole ? 1 : g.end_angle,
        });
        centre(id, g.c_id);
        focus(id, g.focus1_id);
        if (!whole) ends(id, { ArcStart: id }, { ArcEnd: id });
        break;
      }
      case "parabola":
      case "arc_of_parabola": {
        // planegcs's parameter u has the point at v + u²/(4f)·x + u·y; gcs's
        // t at v + t²·f·x + 2t·f·y: t = u / 2f.
        used.add(id);
        const [vx, vy] = xy(g.vertex_id);
        const [fx, fy] = xy(g.focus1_id);
        const f = Math.hypot(fx - vx, fy - vy);
        const whole = g.type === "parabola";
        edits.push({
          edit: "add_parabola_arc", name: id, vx, vy, fx, fy,
          start: whole ? -1 : g.start_angle / (2 * f), end: whole ? 1 : g.end_angle / (2 * f),
        });
        constrain(fresh(`${id}~vertex`), { Coincident: [{ Vertex: id }, pt(g.vertex_id)] });
        focus(id, g.focus1_id);
        if (!whole) ends(id, { ArcStart: id }, { ArcEnd: id });
        break;
      }
      case "bspline": {
        const why = splineNot(g);
        if (why) {
          skip(g, why);
          continue;
        }
        used.add(id);
        edits.push({ edit: "add_spline", name: id, degree: g.degree, points: g.pole_ids.map(xy) });
        g.pole_ids.forEach((pole, k) => {
          constrain(fresh(`${id}~pole${k}`), {
            Coincident: [{ Control: { spline: id, index: k } }, pt(pole)],
          });
        });
        break;
      }
      default:
        continue;
    }
    geometry.add(id);
  }

  // ── Constraints ──────────────────────────────────────────────────────────
  const radius = (id) => byId.get(id).radius;
  const centreOf = (id) => xy(byId.get(id).c_id);
  const isRound = (id) => kind(id) === "circle" || kind(id) === "arc";
  // Whether two circles are outside one another as drawn (planegcs decides
  // a tangency or a distance between them so, when it is made).
  function outside(c1, c2) {
    const [x1, y1] = centreOf(c1);
    const [x2, y2] = centreOf(c2);
    return Math.hypot(x2 - x1, y2 - y1) >= Math.max(radius(c1), radius(c2));
  }
  // Which side of line `l` point `p` is on as drawn: 1 its left, -1 its right.
  function side(l, p) {
    const line = byId.get(l);
    const [x1, y1] = xy(line.p1_id);
    const [x2, y2] = xy(line.p2_id);
    const [x, y] = Array.isArray(p) ? p : xy(p);
    return (x2 - x1) * (y - y1) - (y2 - y1) * (x - x1) >= 0 ? 1 : -1;
  }
  const lineOf = (c, a, b) => lineThrough(c[a], c[b], c.id);

  for (const c of primitives) {
    if (c.type === "param" || GEOMETRY.has(c.type)) continue;
    if (c.driving === false) {
      skip(c, "a reference (driving: false): gcs measures, it does not constrain (`measure`)");
      continue;
    }
    if (c.temporary) {
      skip(c, "temporary: a drag, which gcs does with begin_drag and drag_to");
      continue;
    }
    const refs = Object.entries(c)
      .filter(([k, v]) => k.endsWith("_id") && typeof v === "string")
      .map(([, v]) => v);
    const gone = refs.find((r) => !geometry.has(r));
    if (gone !== undefined) {
      skip(c, `on ${gone}, which is not translated`);
      continue;
    }
    const next = namer(c.id);
    const one = (constraint, v, how) => constrain(next(), constraint, following(v, how));
    // A dimension: its value, or skip.
    const dim = (field) => {
      const v = value(c[field]);
      if (v === null) skip(c, `${field} is a parameter of a geometry: gcs dimensions are numbers or variables`);
      return v;
    };
    switch (c.type) {
      case "arc_rules":
      case "arc_of_ellipse_rules":
      case "arc_of_hyperbola_rules":
      case "arc_of_parabola_rules":
        break; // gcs's arcs keep their ends on them
      case "p2p_coincident":
        one({ Coincident: [pt(c.p1_id), pt(c.p2_id)] });
        break;
      case "p2p_distance": {
        const v = dim("distance");
        if (v) one({ PointDistance: { p1: pt(c.p1_id), p2: pt(c.p2_id), distance: v.number } }, v);
        break;
      }
      case "p2p_angle":
      case "p2p_angle_incr_angle": {
        const v = dim("angle");
        if (!v) break;
        const add = c.incrAngle ?? 0;
        one({ LineAngle: { line: lineOf(c, "p1_id", "p2_id"), angle_rad: v.number + add } }, v, { add });
        break;
      }
      case "p2l_distance": {
        const v = dim("distance");
        if (v) {
          // Signed in gcs: on the side of the line it is drawn on.
          const sign = side(c.l_id, c.p_id);
          one({ PointLineDistance: { point: pt(c.p_id), line: c.l_id, distance: sign * v.number } }, v, { sign });
        }
        break;
      }
      case "point_on_line_pl":
        one({ PointOnLine: { point: pt(c.p_id), line: c.l_id } });
        break;
      case "point_on_line_ppp":
        one({ PointOnLine: { point: pt(c.p_id), line: lineOf(c, "lp1_id", "lp2_id") } });
        break;
      case "point_on_perp_bisector_pl":
      case "point_on_perp_bisector_ppp": {
        // As far from the one end as from the other.
        const [a, b] = c.type.endsWith("_pl")
          ? [byId.get(c.l_id).p1_id, byId.get(c.l_id).p2_id]
          : [c.lp1_id, c.lp2_id];
        one({ EqualLength: [lineThrough(c.p_id, a, c.id), lineThrough(c.p_id, b, c.id)] });
        break;
      }
      case "parallel":
        one({ Parallel: [c.l1_id, c.l2_id] });
        break;
      case "perpendicular_ll":
        one({ Perpendicular: [c.l1_id, c.l2_id] });
        break;
      case "perpendicular_pppp":
        one({ Perpendicular: [lineOf(c, "l1p1_id", "l1p2_id"), lineOf(c, "l2p1_id", "l2p2_id")] });
        break;
      case "l2l_angle_ll":
      case "l2l_angle_pppp": {
        const v = dim("angle");
        if (!v) break;
        const [l1, l2] = c.type.endsWith("_ll")
          ? [c.l1_id, c.l2_id]
          : [lineOf(c, "l1p1_id", "l1p2_id"), lineOf(c, "l2p1_id", "l2p2_id")];
        one({ Angle: { l1, l2, angle_rad: v.number } }, v);
        break;
      }
      case "midpoint_on_line_ll":
      case "midpoint_on_line_pppp": {
        // The middle of the first on the second.
        const [l1, l2] = c.type.endsWith("_ll")
          ? [c.l1_id, c.l2_id]
          : [lineOf(c, "l1p1_id", "l1p2_id"), lineOf(c, "l2p1_id", "l2p2_id")];
        const first = byId.get(l1) ?? null;
        const [a, b] = first ? [xy(first.p1_id), xy(first.p2_id)] : [xy(c.l1p1_id), xy(c.l1p2_id)];
        const middle = fresh(`${c.id}~middle`);
        edits.push({ edit: "add_point", name: middle, x: (a[0] + b[0]) / 2, y: (a[1] + b[1]) / 2 });
        edits.push({ edit: "construction", entity: middle });
        one({ Midpoint: { point: pt(middle), line: l1 } });
        one({ PointOnLine: { point: pt(middle), line: l2 } });
        break;
      }
      case "horizontal_l":
        one({ Horizontal: c.l_id });
        break;
      case "vertical_l":
        one({ Vertical: c.l_id });
        break;
      case "horizontal_pp":
        one({ HorizontalPoints: [pt(c.p1_id), pt(c.p2_id)] });
        break;
      case "vertical_pp":
        one({ VerticalPoints: [pt(c.p1_id), pt(c.p2_id)] });
        break;
      case "coordinate_x":
      case "coordinate_y": {
        const field = c.type === "coordinate_x" ? "x" : "y";
        const v = dim(field);
        const along = field === "x" ? "DistanceX" : "DistanceY";
        if (v) one({ [along]: { p1: pt(c.p_id), p2: pt(theOrigin()), distance: v.number } }, v);
        break;
      }
      case "difference":
      case "equal": {
        // Of two coordinates (or radii, minor radii) of geometry.
        const [p1, p2] = [c.param1, c.param2];
        const objects = [p1, p2].every((p) => p && typeof p === "object" && geometry.has(p.o_id));
        if (!objects || p1.prop !== p2.prop) {
          skip(c, "only between the same parameter of two geometries");
          break;
        }
        const prop = p1.prop;
        if (c.type === "equal") {
          const how = {
            x: { VerticalPoints: [pt(p1.o_id), pt(p2.o_id)] },
            y: { HorizontalPoints: [pt(p1.o_id), pt(p2.o_id)] },
            radius: { EqualRadius: [p1.o_id, p2.o_id] },
            radmin: { EqualMinorRadius: [p1.o_id, p2.o_id] },
          }[prop];
          if (how && (prop === "x" || prop === "y" ? kind(p1.o_id) === "point" && kind(p2.o_id) === "point" : true)) one(how);
          else skip(c, `equal ${prop}s`);
        } else {
          const v = dim("difference");
          if (!v) break;
          // planegcs: param2 − param1 = difference; gcs: x1 − x2 = distance.
          const along = { x: "DistanceX", y: "DistanceY" }[prop];
          if (along && kind(p1.o_id) === "point" && kind(p2.o_id) === "point") {
            one({ [along]: { p1: pt(p2.o_id), p2: pt(p1.o_id), distance: v.number } }, v);
          } else skip(c, `a difference of ${prop}s`);
        }
        break;
      }
      case "proportional":
        skip(c, "a ratio of two parameters: gcs has LengthRatio, of two lines' lengths");
        break;
      case "point_on_circle":
      case "point_on_arc": {
        const curve = c.type === "point_on_circle" ? c.c_id : c.a_id;
        if (shared.has(`${curve}\u0000${c.p_id}`)) contactAt(curve, c.p_id, c.id);
        else one({ PointOnCircle: { point: pt(c.p_id), circle: curve } });
        break;
      }
      case "point_on_ellipse":
      case "point_on_hyperbolic_arc":
      case "point_on_parabolic_arc":
        contactAt(c.e_id, c.p_id, c.id);
        break;
      case "point_on_bspline": {
        // planegcs holds the parameter it is given (a number, or a param of
        // the sketch): the point is where the curve is at it.
        const v = dim("pointparam");
        if (v) heldOn(c.b_id, v.number, c.p_id, c.id);
        break;
      }
      case "tangent_lc":
      case "tangent_la":
        one({ Tangent: { circle: c.type === "tangent_lc" ? c.c_id : c.a_id, line: c.l_id } });
        break;
      case "tangent_le": {
        // At a contact of the ellipse that is on the line.
        const line = byId.get(c.l_id);
        const [x1, y1] = xy(line.p1_id);
        const [x2, y2] = xy(line.p2_id);
        const [cx, cy] = centreOf(c.e_id);
        const d = [x2 - x1, y2 - y1];
        const t = ((cx - x1) * d[0] + (cy - y1) * d[1]) / (d[0] * d[0] + d[1] * d[1]);
        const name = fresh(`${c.id}~on`);
        edits.push({ edit: "add_contact", name, curve: c.e_id, x: x1 + t * d[0], y: y1 + t * d[1] });
        one({ PointOnLine: { point: { OnCurve: name }, line: c.l_id } });
        one({ TangentAt: { a: { OnCurve: name }, b: { LineStart: c.l_id } } });
        break;
      }
      case "tangent_cc":
      case "tangent_aa":
      case "tangent_ca": {
        const [c1, c2] = {
          tangent_cc: [c.c1_id, c.c2_id],
          tangent_aa: [c.a1_id, c.a2_id],
          tangent_ca: [c.c_id, c.a_id],
        }[c.type];
        one({ CircleCircleTangent: { c1, c2, external: outside(c1, c2) } });
        break;
      }
      case "tangent_circumf": {
        // Of two circles by their centres and radii.
        const round = (p, rd) =>
          rd && typeof rd === "object" && rd.prop === "radius" && isRound(rd.o_id) && byId.get(rd.o_id).c_id === p
            ? rd.o_id
            : null;
        const [c1, c2] = [round(c.p1_id, c.rd1), round(c.p2_id, c.rd2)];
        if (c1 && c2) one({ CircleCircleTangent: { c1, c2, external: !c.internal } });
        else skip(c, "only of two circles or arcs, by their centres and radii");
        break;
      }
      case "circle_radius":
      case "arc_radius": {
        const v = dim("radius");
        if (v) one({ Radius: { circle: c.c_id ?? c.a_id, radius: v.number } }, v);
        break;
      }
      case "circle_diameter":
      case "arc_diameter": {
        const v = dim("diameter");
        if (v) one({ Diameter: { circle: c.c_id ?? c.a_id, diameter: v.number } }, v);
        break;
      }
      case "equal_length":
        one({ EqualLength: [c.l1_id, c.l2_id] });
        break;
      case "equal_radius_cc":
        one({ EqualRadius: [c.c1_id, c.c2_id] });
        break;
      case "equal_radius_ca":
        one({ EqualRadius: [c.c1_id, c.a2_id] });
        break;
      case "equal_radius_aa":
        one({ EqualRadius: [c.a1_id, c.a2_id] });
        break;
      case "equal_radii_ee":
      case "equal_radii_ahah": {
        const [a, b] = c.type === "equal_radii_ee" ? [c.e1_id, c.e2_id] : [c.a1_id, c.a2_id];
        one({ EqualMajorRadius: [a, b] });
        one({ EqualMinorRadius: [a, b] });
        break;
      }
      case "equal_focus":
        one({ EqualFocalLength: [c.a1_id, c.a2_id] });
        break;
      case "p2p_symmetric_ppl":
        one({ Symmetric: { p1: pt(c.p1_id), p2: pt(c.p2_id), line: c.l_id } });
        break;
      case "p2p_symmetric_ppp":
        one({ SymmetricPoint: { p1: pt(c.p1_id), p2: pt(c.p2_id), about: pt(c.p_id) } });
        break;
      case "c2cdistance": {
        const v = dim("dist");
        if (v) {
          one({
            CircleCircleDistance: {
              c1: c.c1_id, c2: c.c2_id, external: outside(c.c1_id, c.c2_id),
              distance: v.number, far1: false, far2: false,
            },
          }, v);
        }
        break;
      }
      case "c2ldistance": {
        const v = dim("dist");
        if (v) {
          const left = side(c.l_id, centreOf(c.c_id)) > 0;
          one({ CircleLineDistance: { circle: c.c_id, line: c.l_id, left, distance: v.number, far: false } }, v);
        }
        break;
      }
      case "p2cdistance": {
        const v = dim("distance");
        if (!v) break;
        // Signed in gcs: negative inside, where it is drawn inside.
        const [x, y] = xy(c.p_id);
        const [cx, cy] = centreOf(c.c_id);
        const sign = Math.hypot(x - cx, y - cy) >= radius(c.c_id) ? 1 : -1;
        one({ PointCircleDistance: { point: pt(c.p_id), circle: c.c_id, distance: sign * v.number, far: false } }, v, { sign });
        break;
      }
      case "arc_length": {
        const v = dim("dist");
        if (v) one({ CurveLength: { from: { ArcStart: c.a_id }, to: { ArcEnd: c.a_id }, length: v.number } }, v);
        break;
      }
      case "angle_via_point":
      case "angle_via_two_points":
      case "angle_via_point_and_param":
      case "angle_via_point_and_two_params": {
        // The angle between the curves' tangents where they are at the
        // point (or points); the curves' parameters are where gcs's
        // contacts are.
        const v = dim("angle");
        if (!v) break;
        const [p1, p2] = c.type === "angle_via_two_points" ? [c.p1_id, c.p2_id] : [c.p_id, c.p_id];
        const a = pointOf(c.crv1_id, p1, c.id);
        const b = pointOf(c.crv2_id, p2, c.id);
        one({ AngleAt: { a, b, angle_rad: v.number } }, v);
        break;
      }
      case "perpendicular_line2arc":
      case "perpendicular_arc2line": {
        // An end of the line on an end of the arc (its start, or its end), the
        // line across the arc there.
        const arc = byId.get(c.a_id);
        const [joint, end] = c.type === "perpendicular_line2arc"
          ? [c.p2_id, { ArcStart: c.a_id }]
          : [c.p1_id, { ArcEnd: c.a_id }];
        const at = c.type === "perpendicular_line2arc" ? arc.start_id : arc.end_id;
        if (joint !== at) one({ Coincident: [pt(joint), pt(at)] });
        one({ NormalAt: { a: end, b: { LineStart: lineOf(c, "p1_id", "p2_id") } } });
        break;
      }
      case "internal_alignment_ellipse_focus1":
        one({ Coincident: [pt(c.p1_id), { Focus: c.e_id }] });
        break;
      case "internal_alignment_hyperbola_focus":
      case "internal_alignment_parabola_focus":
        one({ Coincident: [pt(c.p1_id), { Focus: c.e_id }] });
        break;
      case "internal_alignment_ellipse_focus2": {
        one({ SymmetricPoint: { p1: pt(c.p1_id), p2: { Focus: c.e_id }, about: { Center: c.e_id } } });
        break;
      }
      case "internal_alignment_ellipse_major_diameter":
      case "internal_alignment_ellipse_minor_diameter":
      case "internal_alignment_hyperbola_major_diameter":
      case "internal_alignment_hyperbola_minor_diameter": {
        // The point nearer the positive end on it, the other on the other.
        const major = c.type.includes("major");
        const at = axisEnd(byId, c.e_id, major);
        const [d1, d2] = [c.p1_id, c.p2_id].map((p) => {
          const [x, y] = xy(p);
          return Math.hypot(x - at[0], y - at[1]);
        });
        const [near, far] = d1 <= d2 ? [c.p1_id, c.p2_id] : [c.p2_id, c.p1_id];
        if (!major && c.type.includes("hyperbola")) {
          const [plus, minus] = hyperbolaMinor(c.e_id, c.id);
          one({ Coincident: [pt(near), plus] });
          one({ Coincident: [pt(far), minus] });
        } else {
          const end = major ? { MajorEnd: c.e_id } : { MinorEnd: c.e_id };
          one({ Coincident: [pt(near), end] });
          one({ SymmetricPoint: { p1: pt(far), p2: end, about: { Center: c.e_id } } });
        }
        break;
      }
      case "internal_alignment_point2ellipse":
      case "internal_alignment_point2hyperbola": {
        // One coordinate of the point that of an end of an axis, the
        // opposite end, or the other focus.
        const t = c.alignmentType;
        const local = t >= 10 ? t - 10 : t;
        const major = local < 4 || local >= 8;
        const coordinate = local % 2 === 0 ? "x" : "y";
        let ref;
        if (local >= 8) {
          const at = focusAt(byId, c.e_id);
          const centreXY = centreOf(c.e_id);
          ref = oppositeOf(c.e_id, "focus", { Focus: c.e_id }, [2 * centreXY[0] - at[0], 2 * centreXY[1] - at[1]], c.id);
        } else if (!major && t >= 10) {
          ref = hyperbolaMinor(c.e_id, c.id)[local % 4 >= 2 ? 1 : 0];
        } else {
          const end = major ? { MajorEnd: c.e_id } : { MinorEnd: c.e_id };
          const negative = local % 4 >= 2;
          if (negative) {
            const at = axisEnd(byId, c.e_id, major);
            const centreXY = centreOf(c.e_id);
            ref = oppositeOf(c.e_id, major ? "major" : "minor", end, [2 * centreXY[0] - at[0], 2 * centreXY[1] - at[1]], c.id);
          } else ref = end;
        }
        one(coordinate === "x" ? { VerticalPoints: [pt(c.p1_id), ref] } : { HorizontalPoints: [pt(c.p1_id), ref] });
        break;
      }
      case "internal_alignment_bspline_control_point": {
        if (!isRound(c.c_id)) {
          skip(c, "a pole that is not a circle");
          break;
        }
        // The circle's centre on the pole, its radius the pole's weight.
        one({ Coincident: [{ Center: c.c_id }, { Control: { spline: c.b_id, index: c.poleindex } }] });
        one({ Radius: { circle: c.c_id, radius: byId.get(c.b_id).weights[c.poleindex] } });
        break;
      }
      case "internal_alignment_knot_point": {
        const spline = byId.get(c.b_id);
        const last = spline.knots.length - 1;
        if (c.knotindex === 0) one({ Coincident: [pt(c.p_id), { SplineStart: c.b_id }] });
        else if (c.knotindex === last) one({ Coincident: [pt(c.p_id), { SplineEnd: c.b_id }] });
        else heldOn(c.b_id, spline.knots[c.knotindex], c.p_id, c.id);
        break;
      }
      case "tangent_at_bspline_knot": {
        // The line along the curve's tangent at the knot (where it is is up
        // to other constraints).
        const spline = byId.get(c.b_id);
        const last = spline.knots.length - 1;
        const at = c.knotindex === 0 ? { SplineStart: c.b_id }
          : c.knotindex === last ? { SplineEnd: c.b_id }
          : heldOn(c.b_id, spline.knots[c.knotindex], undefined, c.id);
        one({ TangentAt: { a: at, b: { LineStart: c.l_id } } });
        break;
      }
      case "curve_value":
        skip(c, "a point at a parameter of a curve: in gcs a contact held where it is (Sketch::add_contact and fix_entity)");
        break;
      case "perpendicular_circle2arc":
      case "perpendicular_arc2circle":
      case "perpendicular_arc2arc":
        skip(c, "FreeCAD's form of an end of one on an end of the other: in gcs, Coincident and NormalAt");
        break;
      case "snells_law":
        skip(c, "refraction, which gcs has not");
        break;
      default:
        skip(c, "not a constraint of planegcs 1.3 that this knows");
    }
  }
  return { edits, skipped };
}

const GEOMETRY = new Set([
  "point", "line", "circle", "arc", "ellipse", "arc_of_ellipse", "hyperbola",
  "arc_of_hyperbola", "parabola", "arc_of_parabola", "bspline",
]);

// Why a B-spline is not one gcs's add_spline makes, or null: gcs's has
// equal weights and knots spread evenly, the first and last of them
// degree + 1 times over.
function splineNot(g) {
  if (g.periodic) return "periodic: gcs's B-splines are open";
  if (g.weights.some((w) => Math.abs(w - g.weights[0]) > 1e-12)) return "rational: gcs takes weights in the Rust API (Spline), not in a request";
  const last = g.knots.length - 1;
  if (g.mult[0] !== g.degree + 1 || g.mult[last] !== g.degree + 1 || g.mult.slice(1, last).some((m) => m !== 1)) {
    return "knots not clamped and simple: gcs takes other knots in the Rust API (Spline), not in a request";
  }
  const step = (g.knots[last] - g.knots[0]) / last;
  if (g.knots.some((k, i) => Math.abs(k - (g.knots[0] + i * step)) > 1e-9 * Math.max(1, Math.abs(step)))) {
    return "knots not evenly spread: gcs takes other knots in the Rust API (Spline), not in a request";
  }
  return null;
}

// The point of the B-spline `g` (one splineNot passes) over `poles` at its
// parameter `u`, by de Boor's algorithm on gcs's knots (0 to 1).
function splinePoint(g, poles, u) {
  const p = g.degree;
  const n = poles.length;
  const last = g.knots.length - 1;
  const t = (u - g.knots[0]) / (g.knots[last] - g.knots[0]);
  const pieces = n - p;
  const knots = [
    ...Array(p).fill(0),
    ...Array.from({ length: pieces + 1 }, (_, k) => k / pieces),
    ...Array(p).fill(1),
  ];
  let k = p;
  while (k < n - 1 && t >= knots[k + 1]) k++;
  const d = Array.from({ length: p + 1 }, (_, j) => [...poles[j + k - p]]);
  for (let r = 1; r <= p; r++) {
    for (let j = p; j >= r; j--) {
      const i = j + k - p;
      const alpha = (t - knots[i]) / (knots[i + p - r + 1] - knots[i]);
      d[j] = [(1 - alpha) * d[j - 1][0] + alpha * d[j][0], (1 - alpha) * d[j - 1][1] + alpha * d[j][1]];
    }
  }
  return d[p];
}

// Where an end of an axis of an ellipse or a hyperbola is, as drawn (of a
// hyperbola's minor axis, as FreeCAD has it: across the vertex; `other`, its
// end the other way).
function axisEnd(byId, id, major, other = false) {
  const g = byId.get(id);
  const c = byId.get(g.c_id);
  const f = byId.get(g.focus1_id);
  const d = Math.hypot(f.x - c.x, f.y - c.y);
  const [ux, uy] = [(f.x - c.x) / d, (f.y - c.y) / d];
  const hyperbola = g.type.includes("hyperbola");
  const a = Math.sqrt(hyperbola ? d * d - g.radmin * g.radmin : d * d + g.radmin * g.radmin);
  if (major) return [c.x + a * ux, c.y + a * uy];
  const [ox, oy] = hyperbola ? [c.x + a * ux, c.y + a * uy] : [c.x, c.y];
  const b = other ? -g.radmin : g.radmin;
  return [ox - b * uy, oy + b * ux];
}

function focusAt(byId, id) {
  const f = byId.get(byId.get(id).focus1_id);
  return [f.x, f.y];
}

/**
 * `primitives` with the geometry of `model` (the model of a gcs answer to
 * the edits `fromPlanegcs` made of them): what planegcs's `apply_solution`
 * does. Points move, and a circle's, an arc's or a conic's own numbers are
 * as solved; constraints are as they were.
 */
export function applySolution(primitives, model) {
  const sketch = model.sketch ?? model;
  const ids = sketch.names?.entities ?? {};
  const paramsOf = (name) => {
    const k = ids[name];
    if (k === undefined) return null;
    const start = sketch.entities[k].param_start;
    return sketch.params.slice(start, start + 8);
  };
  return primitives.map((p) => {
    const q = paramsOf(p.id);
    if (q === null) return p;
    switch (p.type) {
      case "point":
        return { ...p, x: q[0], y: q[1] };
      case "circle":
        return { ...p, radius: q[2] };
      case "arc":
        return { ...p, radius: q[2], start_angle: q[3], end_angle: wound(q[3], q[4]) };
      case "ellipse":
        return { ...p, radmin: q[4] };
      case "arc_of_ellipse":
      case "arc_of_hyperbola":
        return { ...p, radmin: q[4], start_angle: q[5], end_angle: p.type === "arc_of_ellipse" ? wound(q[5], q[6]) : q[6] };
      case "hyperbola":
        return { ...p, radmin: q[4] };
      case "arc_of_parabola": {
        const f = Math.hypot(q[2] - q[0], q[3] - q[1]);
        return { ...p, start_angle: q[4] * 2 * f, end_angle: q[5] * 2 * f };
      }
      default:
        return p;
    }
  });
  // An end angle no less than the start, less than a turn past it.
  function wound(start, end) {
    let e = end;
    while (e < start) e += TAU;
    while (e - start >= TAU) e -= TAU;
    return e;
  }
}
