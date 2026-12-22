// The cases of migration.mjs: one small planegcs sketch for each kind of
// geometry and constraint the table of docs/FROM_PLANEGCS.md translates,
// drawn off what it asks, held enough to be (mostly) determined.

const { cos, sin, PI, hypot, sqrt } = Math;

class Sketch {
  constructor() {
    this.primitives = [];
    this.n = 0;
  }
  add(o) {
    const id = String(++this.n);
    this.primitives.push({ id, ...o });
    return id;
  }
  get(id) {
    return this.primitives.find((p) => p.id === id);
  }
  point(x, y, fixed = false) {
    return this.add({ type: "point", x, y, fixed });
  }
  line(x1, y1, x2, y2, fixed = false) {
    const p1 = this.point(x1, y1, fixed);
    const p2 = this.point(x2, y2, fixed);
    return this.add({ type: "line", p1_id: p1, p2_id: p2 });
  }
  circle(cx, cy, r, fixed = false) {
    const c = this.point(cx, cy, fixed);
    return this.add({ type: "circle", c_id: c, radius: r });
  }
  arc(cx, cy, r, a0, a1, fixedCentre = false) {
    const c = this.point(cx, cy, fixedCentre);
    const s = this.point(cx + r * cos(a0), cy + r * sin(a0));
    const e = this.point(cx + r * cos(a1), cy + r * sin(a1));
    const a = this.add({ type: "arc", c_id: c, radius: r, start_angle: a0, end_angle: a1, start_id: s, end_id: e });
    this.add({ type: "arc_rules", a_id: a });
    return a;
  }
  // An ellipse about (cx, cy), its major axis at `angle`, radii a > b.
  ellipse(cx, cy, a, b, angle, fixedCentre = false) {
    const c = this.point(cx, cy, fixedCentre);
    const f = sqrt(a * a - b * b);
    const f1 = this.point(cx + f * cos(angle), cy + f * sin(angle));
    return this.add({ type: "ellipse", c_id: c, focus1_id: f1, radmin: b });
  }
  arcOfEllipse(cx, cy, a, b, angle, t0, t1) {
    const c = this.point(cx, cy, true);
    const f = sqrt(a * a - b * b);
    const f1 = this.point(cx + f * cos(angle), cy + f * sin(angle));
    const at = (t) => [cx + a * cos(t) * cos(angle) - b * sin(t) * sin(angle), cy + a * cos(t) * sin(angle) + b * sin(t) * cos(angle)];
    const s = this.point(...at(t0));
    const e = this.point(...at(t1));
    const id = this.add({ type: "arc_of_ellipse", c_id: c, focus1_id: f1, radmin: b, start_angle: t0, end_angle: t1, start_id: s, end_id: e });
    this.add({ type: "arc_of_ellipse_rules", a_id: id });
    return id;
  }
  // A piece of a hyperbola's branch about (cx, cy), its vertex `a` along
  // `angle`, minor radius b.
  arcOfHyperbola(cx, cy, a, b, angle, t0, t1) {
    const c = this.point(cx, cy, true);
    const f = sqrt(a * a + b * b);
    const f1 = this.point(cx + f * cos(angle), cy + f * sin(angle));
    const at = (t) => [
      cx + a * Math.cosh(t) * cos(angle) - b * Math.sinh(t) * sin(angle),
      cy + a * Math.cosh(t) * sin(angle) + b * Math.sinh(t) * cos(angle),
    ];
    const s = this.point(...at(t0));
    const e = this.point(...at(t1));
    const id = this.add({ type: "arc_of_hyperbola", c_id: c, focus1_id: f1, radmin: b, start_angle: t0, end_angle: t1, start_id: s, end_id: e });
    this.add({ type: "arc_of_hyperbola_rules", a_id: id });
    return id;
  }
  // A piece of a parabola, its vertex at (vx, vy), its focus `f` along
  // `angle`, from u0 to u1 (planegcs's parameter: v + u²/4f·x + u·y).
  arcOfParabola(vx, vy, f, angle, u0, u1, fixedVertex = true) {
    const v = this.point(vx, vy, fixedVertex);
    const f1 = this.point(vx + f * cos(angle), vy + f * sin(angle));
    const at = (u) => {
      const [x, y] = [(u * u) / (4 * f), u];
      return [vx + x * cos(angle) - y * sin(angle), vy + x * sin(angle) + y * cos(angle)];
    };
    const s = this.point(...at(u0));
    const e = this.point(...at(u1));
    const id = this.add({ type: "arc_of_parabola", vertex_id: v, focus1_id: f1, start_angle: u0, end_angle: u1, start_id: s, end_id: e });
    this.add({ type: "arc_of_parabola_rules", a_id: id });
    return id;
  }
  c(type, fields) {
    return this.add({ type, ...fields });
  }
  ends(line) {
    const l = this.get(line);
    return [l.p1_id, l.p2_id];
  }
}

export const cases = [];
// A case; `meaning`, where planegcs cannot say (it faults, fails or reads
// the constraint otherwise), how far an answer is from what FreeCAD defines
// the constraint to mean, `why` the reason it cannot.
function kase(name, of, build, meaning, why) {
  const s = new Sketch();
  build(s);
  cases.push({ name, of: [of].flat(), primitives: s.primitives, meaning, why });
}

// ── What FreeCAD means: the points of a conic ────────────────────────────
const byIdOf = (primitives) => new Map(primitives.map((p) => [p.id, p]));
// An ellipse's or a hyperbola's centre, axes and their ends, foci.
function conic(m, id) {
  const g = m.get(id);
  const c = m.get(g.c_id);
  const f = m.get(g.focus1_id);
  const d = hypot(f.x - c.x, f.y - c.y);
  const [ux, uy] = [(f.x - c.x) / d, (f.y - c.y) / d];
  const hyperbola = g.type.includes("hyperbola");
  const a = sqrt(hyperbola ? d * d - g.radmin * g.radmin : d * d + g.radmin * g.radmin);
  const b = g.radmin;
  return {
    a, b, focal: d,
    major: [c.x + a * ux, c.y + a * uy],
    majorOpposite: [c.x - a * ux, c.y - a * uy],
    // (a hyperbola's minor axis is across its vertex, as FreeCAD has it)
    minor: hyperbola ? [c.x + a * ux - b * uy, c.y + a * uy + b * ux] : [c.x - b * uy, c.y + b * ux],
    minorOpposite: hyperbola ? [c.x + a * ux + b * uy, c.y + a * uy - b * ux] : [c.x + b * uy, c.y - b * ux],
    focus2: [2 * c.x - f.x, 2 * c.y - f.y],
  };
}
// The point an alignment type puts a coordinate of a point on, and which.
function aligned(m, e, type) {
  const k = conic(m, e);
  const local = type >= 10 ? type - 10 : type;
  const at = local >= 8 ? k.focus2 : [k.major, k.majorOpposite, k.minor, k.minorOpposite][local >> 1];
  return [at, local % 2];
}

// ── Points and lines ───────────────────────────────────────────────────────
kase("p2p_coincident", "p2p_coincident", (s) => {
  const a = s.point(0, 0, true);
  const b = s.point(0.3, -0.2);
  s.c("p2p_coincident", { p1_id: a, p2_id: b });
});
kase("p2p_distance", "p2p_distance", (s) => {
  const a = s.point(0, 0, true);
  const b = s.point(3, 1);
  s.c("p2p_distance", { p1_id: a, p2_id: b, distance: 5 });
  s.c("p2p_angle", { p1_id: a, p2_id: b, angle: 0.4 });
});
kase("p2p_distance by a param", ["p2p_distance", "param"], (s) => {
  s.primitives.push({ type: "param", name: "d", value: 4.5 });
  const a = s.point(0, 0, true);
  const b = s.point(3, 1);
  s.c("p2p_distance", { p1_id: a, p2_id: b, distance: "d" });
  s.c("horizontal_pp", { p1_id: a, p2_id: b });
});
kase("p2p_angle", "p2p_angle", (s) => {
  const a = s.point(0, 0, true);
  const b = s.point(3, 1);
  s.c("p2p_angle", { p1_id: a, p2_id: b, angle: 1.1 });
  s.c("p2p_distance", { p1_id: a, p2_id: b, distance: 3 });
});
kase("p2p_angle_incr_angle", "p2p_angle_incr_angle", (s) => {
  const a = s.point(0, 0, true);
  const b = s.point(3, 1);
  s.c("p2p_angle_incr_angle", { p1_id: a, p2_id: b, angle: 0.9, incrAngle: 0.2 });
  s.c("p2p_distance", { p1_id: a, p2_id: b, distance: 3 });
});
kase("p2l_distance, left", "p2l_distance", (s) => {
  const l = s.line(0, 0, 4, 0, true);
  const p = s.point(1, 2, false);
  s.c("p2l_distance", { p_id: p, l_id: l, distance: 3 });
  s.c("coordinate_x", { p_id: p, x: 1 });
});
kase("p2l_distance, right", "p2l_distance", (s) => {
  const l = s.line(0, 0, 4, 1, true);
  const p = s.point(1, -2);
  s.c("p2l_distance", { p_id: p, l_id: l, distance: 1.5 });
  s.c("coordinate_x", { p_id: p, x: 1 });
});
kase("point_on_line_pl", "point_on_line_pl", (s) => {
  const l = s.line(0, 0, 4, 1, true);
  const p = s.point(1, 0.8);
  s.c("point_on_line_pl", { p_id: p, l_id: l });
  s.c("coordinate_x", { p_id: p, x: 2 });
});
kase("point_on_line_ppp", "point_on_line_ppp", (s) => {
  const a = s.point(0, 0, true);
  const b = s.point(4, 1, true);
  const p = s.point(2, 2);
  s.c("point_on_line_ppp", { p_id: p, lp1_id: a, lp2_id: b });
  s.c("coordinate_y", { p_id: p, y: 0.25 });
});
kase("point_on_perp_bisector_pl", "point_on_perp_bisector_pl", (s) => {
  const l = s.line(0, 0, 4, 0, true);
  const p = s.point(1, 2);
  s.c("point_on_perp_bisector_pl", { p_id: p, l_id: l });
  s.c("coordinate_y", { p_id: p, y: 3 });
});
kase("point_on_perp_bisector_ppp", "point_on_perp_bisector_ppp", (s) => {
  const a = s.point(0, 0, true);
  const b = s.point(4, 2, true);
  const p = s.point(1, 3);
  s.c("point_on_perp_bisector_ppp", { p_id: p, lp1_id: a, lp2_id: b });
  s.c("coordinate_x", { p_id: p, x: 1.5 });
});
kase("parallel", "parallel", (s) => {
  const l1 = s.line(0, 0, 4, 1, true);
  const l2 = s.line(0, 2, 4, 4);
  const [a] = s.ends(l2);
  s.c("coordinate_x", { p_id: a, x: 0 });
  s.c("coordinate_y", { p_id: a, y: 2 });
  s.c("parallel", { l1_id: l1, l2_id: l2 });
  s.c("p2p_distance", { p1_id: s.ends(l2)[0], p2_id: s.ends(l2)[1], distance: 4 });
});
kase("perpendicular_ll", "perpendicular_ll", (s) => {
  const l1 = s.line(0, 0, 4, 1, true);
  const l2 = s.line(2, 0.5, 1, 3);
  const [a, b] = s.ends(l2);
  s.c("point_on_line_pl", { p_id: a, l_id: l1 });
  s.c("coordinate_x", { p_id: a, x: 2 });
  s.c("perpendicular_ll", { l1_id: l1, l2_id: l2 });
  s.c("p2p_distance", { p1_id: a, p2_id: b, distance: 2 });
});
kase("perpendicular_pppp", "perpendicular_pppp", (s) => {
  const [a, b] = [s.point(0, 0, true), s.point(4, 1, true)];
  const [c, d] = [s.point(2, 0.5, true), s.point(1, 3)];
  s.c("perpendicular_pppp", { l1p1_id: a, l1p2_id: b, l2p1_id: c, l2p2_id: d });
  s.c("p2p_distance", { p1_id: c, p2_id: d, distance: 2 });
});
kase("l2l_angle_ll", "l2l_angle_ll", (s) => {
  const l1 = s.line(0, 0, 4, 0, true);
  const l2 = s.line(0, 0.01, 3, 2);
  const [a, b] = s.ends(l2);
  s.c("p2p_coincident", { p1_id: a, p2_id: s.ends(l1)[0] });
  s.c("l2l_angle_ll", { l1_id: l1, l2_id: l2, angle: 0.7 });
  s.c("p2p_distance", { p1_id: a, p2_id: b, distance: 3 });
});
kase("l2l_angle_pppp", "l2l_angle_pppp", (s) => {
  const [a, b] = [s.point(0, 0, true), s.point(4, 0, true)];
  const [c, d] = [s.point(1, 1, true), s.point(3, 3)];
  s.c("l2l_angle_pppp", { l1p1_id: a, l1p2_id: b, l2p1_id: c, l2p2_id: d, angle: 1.2 });
  s.c("p2p_distance", { p1_id: c, p2_id: d, distance: 2 });
});
kase("midpoint_on_line_ll", "midpoint_on_line_ll", (s) => {
  const l1 = s.line(0, 0, 4, 1);
  const l2 = s.line(2.5, -2, 2.5, 3, true);
  const [a, b] = s.ends(l1);
  s.c("coordinate_x", { p_id: a, x: 0 });
  s.c("coordinate_y", { p_id: a, y: 0 });
  s.c("horizontal_l", { l_id: l1 });
  s.c("midpoint_on_line_ll", { l1_id: l1, l2_id: l2 });
});
kase("midpoint_on_line_pppp", "midpoint_on_line_pppp", (s) => {
  const [a, b] = [s.point(0, 0, true), s.point(4, 1)];
  const [c, d] = [s.point(2.5, -2, true), s.point(2.5, 3, true)];
  s.c("horizontal_pp", { p1_id: a, p2_id: b });
  s.c("midpoint_on_line_pppp", { l1p1_id: a, l1p2_id: b, l2p1_id: c, l2p2_id: d });
});
kase("horizontal_l, vertical_l", ["horizontal_l", "vertical_l"], (s) => {
  const l1 = s.line(0, 0, 4, 0.5);
  const l2 = s.line(4.2, 0.3, 4.5, 3);
  s.c("coordinate_x", { p_id: s.ends(l1)[0], x: 0 });
  s.c("coordinate_y", { p_id: s.ends(l1)[0], y: 0 });
  s.c("p2p_coincident", { p1_id: s.ends(l1)[1], p2_id: s.ends(l2)[0] });
  s.c("horizontal_l", { l_id: l1 });
  s.c("vertical_l", { l_id: l2 });
  s.c("p2p_distance", { p1_id: s.ends(l1)[0], p2_id: s.ends(l1)[1], distance: 4 });
  s.c("p2p_distance", { p1_id: s.ends(l2)[0], p2_id: s.ends(l2)[1], distance: 3 });
});
kase("horizontal_pp, vertical_pp", ["horizontal_pp", "vertical_pp"], (s) => {
  const a = s.point(0, 0, true);
  const b = s.point(3, 0.4);
  const c = s.point(3.3, 2);
  s.c("horizontal_pp", { p1_id: a, p2_id: b });
  s.c("vertical_pp", { p1_id: b, p2_id: c });
  s.c("coordinate_x", { p_id: b, x: 3 });
  s.c("coordinate_y", { p_id: c, y: 2 });
});
kase("coordinate_x, coordinate_y", ["coordinate_x", "coordinate_y"], (s) => {
  const p = s.point(1, 1);
  s.c("coordinate_x", { p_id: p, x: -2 });
  s.c("coordinate_y", { p_id: p, y: 3.5 });
});
kase("difference of x and of y", "difference", (s) => {
  const a = s.point(0, 0, true);
  const b = s.point(1, 1);
  s.c("difference", { param1: { o_id: a, prop: "x" }, param2: { o_id: b, prop: "x" }, difference: 2.5 });
  s.c("difference", { param1: { o_id: a, prop: "y" }, param2: { o_id: b, prop: "y" }, difference: -1.5 });
});
kase("equal x, equal y, equal radius", "equal", (s) => {
  const a = s.point(1, 2, true);
  const b = s.point(1.5, 5);
  const c = s.point(4, 2.5);
  s.c("equal", { param1: { o_id: a, prop: "x" }, param2: { o_id: b, prop: "x" } });
  s.c("equal", { param1: { o_id: a, prop: "y" }, param2: { o_id: c, prop: "y" } });
  s.c("coordinate_y", { p_id: b, y: 5 });
  s.c("coordinate_x", { p_id: c, x: 4 });
  const c1 = s.circle(0, 0, 1, true);
  const c2 = s.circle(5, 0, 1.5, true);
  s.c("circle_radius", { c_id: c1, radius: 2 });
  s.c("equal", { param1: { o_id: c1, prop: "radius" }, param2: { o_id: c2, prop: "radius" } });
});

// ── Circles and arcs ──────────────────────────────────────────────────────
kase("point_on_circle", "point_on_circle", (s) => {
  const c = s.circle(0, 0, 2, true);
  s.c("circle_radius", { c_id: c, radius: 2 });
  const p = s.point(1, 2.5);
  s.c("point_on_circle", { p_id: p, c_id: c });
  s.c("coordinate_x", { p_id: p, x: 1 });
});
kase("point_on_arc", "point_on_arc", (s) => {
  const a = s.arc(0, 0, 2, 0, PI / 2, true);
  s.c("arc_radius", { a_id: a, radius: 2 });
  const p = s.point(1, 2.5);
  s.c("point_on_arc", { p_id: p, a_id: a });
  s.c("coordinate_x", { p_id: p, x: 1 });
});
kase("arc and its rules", ["arc", "arc_rules", "arc_radius"], (s) => {
  const a = s.arc(0, 0, 2, 0.1, 1.4, true);
  const arc = s.get(a);
  s.c("arc_radius", { a_id: a, radius: 3 });
  s.c("coordinate_y", { p_id: arc.start_id, y: 0 });
  s.c("coordinate_x", { p_id: arc.end_id, x: 0 });
});
kase("tangent_lc", "tangent_lc", (s) => {
  const c = s.circle(0, 0, 2, true);
  s.c("circle_radius", { c_id: c, radius: 2 });
  const l = s.line(-3, 2.4, 3, 2.6);
  s.c("tangent_lc", { l_id: l, c_id: c });
  s.c("horizontal_l", { l_id: l });
  s.c("coordinate_x", { p_id: s.ends(l)[0], x: -3 });
  s.c("coordinate_x", { p_id: s.ends(l)[1], x: 3 });
});
kase("tangent_la", "tangent_la", (s) => {
  const a = s.arc(0, 0, 2, 0.3, 2.8, true);
  s.c("arc_radius", { a_id: a, radius: 2 });
  const l = s.line(-3, 2.4, 3, 2.6);
  s.c("tangent_la", { l_id: l, a_id: a });
  s.c("horizontal_l", { l_id: l });
  s.c("coordinate_x", { p_id: s.ends(l)[0], x: -3 });
  s.c("coordinate_x", { p_id: s.ends(l)[1], x: 3 });
});
kase("tangent_cc, outside", "tangent_cc", (s) => {
  const c1 = s.circle(0, 0, 2, true);
  s.c("circle_radius", { c_id: c1, radius: 2 });
  const c2 = s.circle(3.5, 0.5, 1);
  s.c("circle_radius", { c_id: c2, radius: 1 });
  s.c("coordinate_y", { p_id: s.get(c2).c_id, y: 0.5 });
  s.c("tangent_cc", { c1_id: c1, c2_id: c2 });
});
kase("tangent_cc, inside", "tangent_cc", (s) => {
  const c1 = s.circle(0, 0, 3, true);
  s.c("circle_radius", { c_id: c1, radius: 3 });
  const c2 = s.circle(1.2, 0.3, 1);
  s.c("circle_radius", { c_id: c2, radius: 1 });
  s.c("coordinate_y", { p_id: s.get(c2).c_id, y: 0.3 });
  s.c("tangent_cc", { c1_id: c1, c2_id: c2 });
});
kase("tangent_ca", "tangent_ca", (s) => {
  const c1 = s.circle(0, 0, 2, true);
  s.c("circle_radius", { c_id: c1, radius: 2 });
  const a = s.arc(3.5, 0.5, 1, 2, 4.5);
  s.c("arc_radius", { a_id: a, radius: 1 });
  s.c("coordinate_y", { p_id: s.get(a).c_id, y: 0.5 });
  s.c("tangent_ca", { c_id: c1, a_id: a });
});
kase("tangent_aa", "tangent_aa", (s) => {
  const a1 = s.arc(0, 0, 2, -1, 1, true);
  s.c("arc_radius", { a_id: a1, radius: 2 });
  const a2 = s.arc(3.5, 0.5, 1, 2, 4.5);
  s.c("arc_radius", { a_id: a2, radius: 1 });
  s.c("coordinate_y", { p_id: s.get(a2).c_id, y: 0.5 });
  s.c("tangent_aa", { a1_id: a1, a2_id: a2 });
});
kase("tangent_circumf", "tangent_circumf", (s) => {
  const c1 = s.circle(0, 0, 2, true);
  s.c("circle_radius", { c_id: c1, radius: 2 });
  const c2 = s.circle(3.5, 0.5, 1);
  s.c("circle_radius", { c_id: c2, radius: 1 });
  s.c("coordinate_y", { p_id: s.get(c2).c_id, y: 0.5 });
  s.c("tangent_circumf", {
    p1_id: s.get(c1).c_id, p2_id: s.get(c2).c_id,
    rd1: { o_id: c1, prop: "radius" }, rd2: { o_id: c2, prop: "radius" }, internal: false,
  });
});
kase("circle_radius, circle_diameter", ["circle_radius", "circle_diameter"], (s) => {
  const c1 = s.circle(0, 0, 1, true);
  const c2 = s.circle(5, 0, 1, true);
  s.c("circle_radius", { c_id: c1, radius: 2.5 });
  s.c("circle_diameter", { c_id: c2, diameter: 3 });
});
kase("arc_diameter", "arc_diameter", (s) => {
  const a = s.arc(0, 0, 1, 0, 2, true);
  const arc = s.get(a);
  s.c("arc_diameter", { a_id: a, diameter: 3 });
  s.c("coordinate_y", { p_id: arc.start_id, y: 0 });
  s.c("p2p_angle", { p1_id: arc.c_id, p2_id: arc.end_id, angle: 2 });
});
kase("equal_length", "equal_length", (s) => {
  const l1 = s.line(0, 0, 4, 0, true);
  const l2 = s.line(0, 1, 3, 1);
  s.c("coordinate_x", { p_id: s.ends(l2)[0], x: 0 });
  s.c("coordinate_y", { p_id: s.ends(l2)[0], y: 1 });
  s.c("horizontal_l", { l_id: l2 });
  s.c("equal_length", { l1_id: l1, l2_id: l2 });
});
kase("equal_radius_cc, _ca, _aa", ["equal_radius_cc", "equal_radius_ca", "equal_radius_aa"], (s) => {
  const c1 = s.circle(0, 0, 2, true);
  s.c("circle_radius", { c_id: c1, radius: 2 });
  const c2 = s.circle(5, 0, 1, true);
  const a1 = s.arc(10, 0, 1.5, 0, 2, true);
  const a2 = s.arc(15, 0, 1, 0, 2, true);
  s.c("equal_radius_cc", { c1_id: c1, c2_id: c2 });
  s.c("equal_radius_ca", { c1_id: c1, a2_id: a1 });
  s.c("equal_radius_aa", { a1_id: a1, a2_id: a2 });
  for (const a of [a1, a2]) {
    s.c("coordinate_y", { p_id: s.get(a).start_id, y: 0 });
    s.c("p2p_angle", { p1_id: s.get(a).c_id, p2_id: s.get(a).end_id, angle: 2 });
  }
});
kase("p2p_symmetric_ppl", "p2p_symmetric_ppl", (s) => {
  const l = s.line(0, 0, 4, 1, true);
  const a = s.point(1, 2, true);
  const b = s.point(2, -1);
  s.c("p2p_symmetric_ppl", { p1_id: a, p2_id: b, l_id: l });
});
kase("p2p_symmetric_ppp", "p2p_symmetric_ppp", (s) => {
  const m = s.point(1, 1, true);
  const a = s.point(0, 0, true);
  const b = s.point(2.5, 1.5);
  s.c("p2p_symmetric_ppp", { p1_id: a, p2_id: b, p_id: m });
});
kase("c2cdistance, outside", "c2cdistance", (s) => {
  const c1 = s.circle(0, 0, 2, true);
  s.c("circle_radius", { c_id: c1, radius: 2 });
  const c2 = s.circle(4, 0.5, 1);
  s.c("circle_radius", { c_id: c2, radius: 1 });
  s.c("coordinate_y", { p_id: s.get(c2).c_id, y: 0.5 });
  s.c("c2cdistance", { c1_id: c1, c2_id: c2, dist: 1.5 });
});
kase("c2cdistance, inside", "c2cdistance", (s) => {
  const c1 = s.circle(0, 0, 4, true);
  s.c("circle_radius", { c_id: c1, radius: 4 });
  const c2 = s.circle(1, 0.5, 1);
  s.c("circle_radius", { c_id: c2, radius: 1 });
  s.c("coordinate_y", { p_id: s.get(c2).c_id, y: 0.5 });
  s.c("c2cdistance", { c1_id: c1, c2_id: c2, dist: 0.8 });
});
kase("c2ldistance, both sides", "c2ldistance", (s) => {
  const l = s.line(0, 0, 6, 1, true);
  const c1 = s.circle(2, 2, 1);
  const c2 = s.circle(4, -2, 1);
  for (const [c, x] of [[c1, 2], [c2, 4]]) {
    s.c("circle_radius", { c_id: c, radius: 1 });
    s.c("coordinate_x", { p_id: s.get(c).c_id, x });
  }
  s.c("c2ldistance", { c_id: c1, l_id: l, dist: 1.5 });
  s.c("c2ldistance", { c_id: c2, l_id: l, dist: 0.5 });
});
kase("p2cdistance, outside", "p2cdistance", (s) => {
  const c = s.circle(0, 0, 2, true);
  s.c("circle_radius", { c_id: c, radius: 2 });
  const p = s.point(3, 1);
  s.c("p2cdistance", { p_id: p, c_id: c, distance: 1.5 });
  s.c("coordinate_y", { p_id: p, y: 1 });
});
kase("p2cdistance, inside", "p2cdistance", (s) => {
  const c = s.circle(0, 0, 3, true);
  s.c("circle_radius", { c_id: c, radius: 3 });
  const p = s.point(1, 1);
  s.c("p2cdistance", { p_id: p, c_id: c, distance: 1.2 });
  s.c("coordinate_y", { p_id: p, y: 1 });
});
kase("arc_length", "arc_length", (s) => {
  const a = s.arc(0, 0, 2, 0, 1.2, true);
  s.c("arc_radius", { a_id: a, radius: 2 });
  s.c("coordinate_y", { p_id: s.get(a).start_id, y: 0 });
  s.c("arc_length", { a_id: a, dist: 3 });
});
kase("angle_via_point, two arcs end to end", "angle_via_point", (s) => {
  // The second arc turns on from the first's end, the way it does: their
  // tangents, both counter-clockwise, are one way there (angle 0).
  const a1 = s.arc(0, 0, 2, 0, PI / 2, true);
  s.c("arc_radius", { a_id: a1, radius: 2 });
  const joint = s.get(a1).end_id;
  const c = s.point(0.1, 0.9);
  const e = s.point(0.1 + 1.2 * cos(PI / 2 + 1.5), 0.9 + 1.2 * sin(PI / 2 + 1.5));
  const a2 = s.add({ type: "arc", c_id: c, radius: 1.2, start_angle: PI / 2, end_angle: PI / 2 + 1.5, start_id: joint, end_id: e });
  s.c("arc_rules", { a_id: a2 });
  s.c("arc_radius", { a_id: a2, radius: 1.2 });
  s.c("angle_via_point", { crv1_id: a1, crv2_id: a2, p_id: joint, angle: 0 });
  s.c("p2p_angle", { p1_id: c, p2_id: e, angle: PI / 2 + 1.5 });
});
kase("angle_via_point, a line across a circle", "angle_via_point", (s) => {
  // At 30° round the circle its tangent runs at 120°: 60° on from it, the
  // line runs to the left.
  const c = s.circle(0, 0, 2, true);
  s.c("circle_radius", { c_id: c, radius: 2 });
  const l = s.line(1.7, 1.05, 0, 1.3);
  const [a] = s.ends(l);
  s.c("point_on_circle", { p_id: a, c_id: c });
  s.c("coordinate_y", { p_id: a, y: 1 });
  s.c("angle_via_point", { crv1_id: c, crv2_id: l, p_id: a, angle: PI / 3 });
  s.c("p2p_distance", { p1_id: a, p2_id: s.ends(l)[1], distance: 2 });
});
kase("perpendicular_line2arc", "perpendicular_line2arc", (s) => {
  const a = s.arc(0, 0, 2, 0.5, 2, true);
  s.c("arc_radius", { a_id: a, radius: 2 });
  s.c("p2p_angle", { p1_id: s.get(a).c_id, p2_id: s.get(a).start_id, angle: 0.5 });
  const p1 = s.point(3, 3);
  const p2 = s.point(1.6, 1.1);
  s.c("perpendicular_line2arc", { p1_id: p1, p2_id: p2, a_id: a });
  s.c("p2p_distance", { p1_id: p1, p2_id: p2, distance: 2 });
});
kase("perpendicular_arc2line", "perpendicular_arc2line", (s) => {
  const a = s.arc(0, 0, 2, 0.5, 2, true);
  s.c("arc_radius", { a_id: a, radius: 2 });
  s.c("p2p_angle", { p1_id: s.get(a).c_id, p2_id: s.get(a).end_id, angle: 2 });
  const p1 = s.point(-0.7, 1.9);
  const p2 = s.point(-1.5, 3.5);
  s.c("perpendicular_arc2line", { a_id: a, p1_id: p1, p2_id: p2 });
  s.c("p2p_distance", { p1_id: p1, p2_id: p2, distance: 2 });
});

// ── Ellipses, hyperbolas, parabolas ──────────────────────────────────────
kase("ellipse and its focus", ["ellipse", "internal_alignment_ellipse_focus1"], (s) => {
  const e = s.ellipse(0, 0, 3, 2, 0.3, true);
  const f = s.get(e).focus1_id;
  s.c("p2p_distance", { p1_id: s.get(e).c_id, p2_id: f, distance: 2 });
  s.c("p2p_angle", { p1_id: s.get(e).c_id, p2_id: f, angle: 0.5 });
  const g = s.point(2, 1);
  s.c("internal_alignment_ellipse_focus1", { e_id: e, p1_id: g });
});
kase("internal_alignment_ellipse_focus2", "internal_alignment_ellipse_focus2", (s) => {
  const e = s.ellipse(0, 0, 3, 2, 0.3, true);
  const f = s.get(e).focus1_id;
  s.c("p2p_distance", { p1_id: s.get(e).c_id, p2_id: f, distance: 2 });
  s.c("p2p_angle", { p1_id: s.get(e).c_id, p2_id: f, angle: 0.5 });
  const g = s.point(-2, -1);
  s.c("internal_alignment_ellipse_focus2", { e_id: e, p1_id: g });
});
kase("ellipse diameters", ["internal_alignment_ellipse_major_diameter", "internal_alignment_ellipse_minor_diameter"], (s) => {
  const e = s.ellipse(0, 0, 3, 2, 0.3, true);
  const f = s.get(e).focus1_id;
  s.c("p2p_distance", { p1_id: s.get(e).c_id, p2_id: f, distance: 2 });
  s.c("p2p_angle", { p1_id: s.get(e).c_id, p2_id: f, angle: 0.5 });
  const [m1, m2] = [s.point(2.5, 1.2), s.point(-2.8, -0.6)];
  const [n1, n2] = [s.point(-0.4, 1.8), s.point(0.5, -1.9)];
  s.c("internal_alignment_ellipse_major_diameter", { e_id: e, p1_id: m1, p2_id: m2 });
  s.c("internal_alignment_ellipse_minor_diameter", { e_id: e, p1_id: n1, p2_id: n2 });
});
kase("internal_alignment_point2ellipse", "internal_alignment_point2ellipse", (s) => {
  const e = s.ellipse(0, 0, 3, 2, 0.3, true);
  const f = s.get(e).focus1_id;
  s.c("p2p_distance", { p1_id: s.get(e).c_id, p2_id: f, distance: 2 });
  s.c("p2p_angle", { p1_id: s.get(e).c_id, p2_id: f, angle: 0.5 });
  const p = s.point(2.5, 1.2);
  s.c("internal_alignment_point2ellipse", { e_id: e, p1_id: p, alignmentType: 0 });
  s.c("coordinate_y", { p_id: p, y: 1.2 });
});
const everyType = (first) => (s) => {
  const hyperbola = first >= 10;
  const e = hyperbola ? s.arcOfHyperbola(0, 0, 2, 1.5, 0.3, -1, 1) : s.ellipse(0, 0, 3, 2, 0.3, true);
  const g = s.get(e);
  s.c("p2p_distance", { p1_id: g.c_id, p2_id: g.focus1_id, distance: hyperbola ? 2.5 : sqrt(5) });
  s.c("p2p_angle", { p1_id: g.c_id, p2_id: g.focus1_id, angle: 0.3 });
  if (hyperbola) {
    s.c("p2p_distance", { p1_id: g.c_id, p2_id: g.start_id, distance: 2.6 });
    s.c("p2p_distance", { p1_id: g.c_id, p2_id: g.end_id, distance: 2.6 });
  }
  const spots = [[2.5, 1.2], [-2.8, -0.6], [-0.4, 1.8], [0.5, -1.9], [-1.5, -1]].slice(0, hyperbola ? 4 : 5);
  spots.forEach(([x, y], k) => {
    const p = s.point(x, y);
    s.c(hyperbola ? "internal_alignment_point2hyperbola" : "internal_alignment_point2ellipse", { e_id: e, p1_id: p, alignmentType: first + 2 * k });
    s.c(hyperbola ? "internal_alignment_point2hyperbola" : "internal_alignment_point2ellipse", { e_id: e, p1_id: p, alignmentType: first + 2 * k + 1 });
  });
};
const alignmentsMet = (primitives) => {
  const m = byIdOf(primitives);
  let most = 0;
  for (const c of primitives) {
    if (!c.type?.startsWith("internal_alignment_point2")) continue;
    const [at, which] = aligned(m, c.e_id, c.alignmentType);
    const p = m.get(c.p1_id);
    most = Math.max(most, Math.abs((which ? p.y : p.x) - at[which]));
  }
  return most;
};
kase("internal_alignment_point2ellipse, every type", "internal_alignment_point2ellipse", everyType(0), alignmentsMet,
  "planegcs 1.3.0 takes every alignmentType as 0 (EllipsePositiveMajorX)");
kase("internal_alignment_point2hyperbola, every type", "internal_alignment_point2hyperbola", everyType(10), alignmentsMet,
  "planegcs 1.3.0 takes every alignmentType as 0 (EllipsePositiveMajorX)");
kase("point_on_ellipse", "point_on_ellipse", (s) => {
  const e = s.ellipse(0, 0, 3, 2, 0.3, true);
  const f = s.get(e).focus1_id;
  s.c("p2p_distance", { p1_id: s.get(e).c_id, p2_id: f, distance: 2 });
  s.c("p2p_angle", { p1_id: s.get(e).c_id, p2_id: f, angle: 0.5 });
  const p = s.point(1, 2.5);
  s.c("point_on_ellipse", { p_id: p, e_id: e });
  s.c("coordinate_x", { p_id: p, x: 1 });
});
kase("tangent_le", "tangent_le", (s) => {
  const e = s.ellipse(0, 0, 3, 2, 0, true);
  const f = s.get(e).focus1_id;
  s.c("p2p_distance", { p1_id: s.get(e).c_id, p2_id: f, distance: sqrt(5) });
  s.c("p2p_angle", { p1_id: s.get(e).c_id, p2_id: f, angle: 0 });
  const l = s.line(-4, 2.6, 4, 2.4);
  s.c("tangent_le", { l_id: l, e_id: e });
  s.c("horizontal_l", { l_id: l });
  s.c("coordinate_x", { p_id: s.ends(l)[0], x: -4 });
  s.c("coordinate_x", { p_id: s.ends(l)[1], x: 4 });
});
kase("equal_radii_ee", "equal_radii_ee", (s) => {
  const e1 = s.ellipse(0, 0, 3, 2, 0, true);
  const f1 = s.get(e1).focus1_id;
  s.c("p2p_distance", { p1_id: s.get(e1).c_id, p2_id: f1, distance: sqrt(5) });
  s.c("p2p_angle", { p1_id: s.get(e1).c_id, p2_id: f1, angle: 0 });
  const l = s.line(-4, 2, 4, 2, true);
  s.c("tangent_le", { l_id: l, e_id: e1 });
  const e2 = s.ellipse(8, 0, 2.5, 1.5, 0.4, true);
  const f2 = s.get(e2).focus1_id;
  s.c("p2p_angle", { p1_id: s.get(e2).c_id, p2_id: f2, angle: 0.4 });
  s.c("equal_radii_ee", { e1_id: e1, e2_id: e2 });
}, (primitives) => {
  const m = byIdOf(primitives);
  const [k1, k2] = primitives.filter((p) => p.type === "ellipse").map((p) => conic(m, p.id));
  return Math.max(Math.abs(k1.a - k2.a), Math.abs(k1.b - k2.b));
}, "planegcs 1.3.0 faults on equal_radii_ee (its wasm traps)");
kase("arc_of_ellipse and its rules", ["arc_of_ellipse", "arc_of_ellipse_rules"], (s) => {
  const a = s.arcOfEllipse(0, 0, 3, 2, 0.3, 0.2, 2);
  const arc = s.get(a);
  s.c("p2p_distance", { p1_id: arc.c_id, p2_id: arc.focus1_id, distance: sqrt(5) });
  s.c("p2p_angle", { p1_id: arc.c_id, p2_id: arc.focus1_id, angle: 0.3 });
  s.c("p2p_distance", { p1_id: arc.c_id, p2_id: arc.start_id, distance: 2.6 });
  s.c("p2p_distance", { p1_id: arc.c_id, p2_id: arc.end_id, distance: 2.1 });
});
kase("arc_of_hyperbola and its rules", ["arc_of_hyperbola", "arc_of_hyperbola_rules", "internal_alignment_hyperbola_focus"], (s) => {
  const a = s.arcOfHyperbola(0, 0, 2, 1, 0.3, -0.8, 1.1);
  const arc = s.get(a);
  s.c("p2p_distance", { p1_id: arc.c_id, p2_id: arc.focus1_id, distance: 2.4 });
  s.c("p2p_angle", { p1_id: arc.c_id, p2_id: arc.focus1_id, angle: 0.3 });
  const g = s.point(2, 1);
  s.c("internal_alignment_hyperbola_focus", { e_id: a, p1_id: g });
  s.c("p2p_distance", { p1_id: arc.c_id, p2_id: arc.start_id, distance: 2.6 });
  s.c("p2p_distance", { p1_id: arc.c_id, p2_id: arc.end_id, distance: 3.1 });
});
kase("point_on_hyperbolic_arc", "point_on_hyperbolic_arc", (s) => {
  const a = s.arcOfHyperbola(0, 0, 2, 1, 0, -1, 1);
  const arc = s.get(a);
  s.c("p2p_distance", { p1_id: arc.c_id, p2_id: arc.focus1_id, distance: sqrt(5) });
  s.c("p2p_angle", { p1_id: arc.c_id, p2_id: arc.focus1_id, angle: 0 });
  s.c("p2p_distance", { p1_id: arc.c_id, p2_id: arc.start_id, distance: 3 });
  s.c("p2p_distance", { p1_id: arc.c_id, p2_id: arc.end_id, distance: 3 });
  s.c("internal_alignment_hyperbola_major_diameter", { e_id: a, p1_id: s.point(2.1, 0.1), p2_id: s.point(-2, 0.2) });
  const p = s.point(2.6, 0.9);
  s.c("point_on_hyperbolic_arc", { p_id: p, e_id: a });
  s.c("coordinate_y", { p_id: p, y: 0.8 });
});
kase("equal_radii_ahah", "equal_radii_ahah", (s) => {
  const a1 = s.arcOfHyperbola(0, 0, 2, 1, 0, -1, 1);
  const h1 = s.get(a1);
  s.c("p2p_distance", { p1_id: h1.c_id, p2_id: h1.focus1_id, distance: sqrt(5) });
  s.c("p2p_angle", { p1_id: h1.c_id, p2_id: h1.focus1_id, angle: 0 });
  s.c("internal_alignment_hyperbola_major_diameter", { e_id: a1, p1_id: s.point(2.1, 0.1), p2_id: s.point(-2, 0.2) });
  const a2 = s.arcOfHyperbola(8, 0, 1.5, 1.2, 0.4, -1, 1);
  const h2 = s.get(a2);
  s.c("p2p_angle", { p1_id: h2.c_id, p2_id: h2.focus1_id, angle: 0.4 });
  s.c("equal_radii_ahah", { a1_id: a1, a2_id: a2 });
  for (const h of [h1, h2]) {
    s.c("p2p_distance", { p1_id: h.c_id, p2_id: h.start_id, distance: 3 });
    s.c("p2p_distance", { p1_id: h.c_id, p2_id: h.end_id, distance: 3 });
  }
}, (primitives) => {
  const m = byIdOf(primitives);
  const [a1, a2] = primitives.filter((p) => p.type === "arc_of_hyperbola").map((p) => conic(m, p.id));
  return Math.max(Math.abs(a1.a - a2.a), Math.abs(a1.b - a2.b));
}, "planegcs 1.3.0 faults on equal_radii_ahah (its wasm traps)");
kase("arc_of_parabola and its rules", ["arc_of_parabola", "arc_of_parabola_rules", "internal_alignment_parabola_focus"], (s) => {
  const a = s.arcOfParabola(0, 0, 0.5, 0.2, -1.5, 2);
  const arc = s.get(a);
  s.c("p2p_distance", { p1_id: arc.vertex_id, p2_id: arc.focus1_id, distance: 0.75 });
  s.c("p2p_angle", { p1_id: arc.vertex_id, p2_id: arc.focus1_id, angle: 0.3 });
  const g = s.point(0.6, 0.3);
  s.c("internal_alignment_parabola_focus", { e_id: a, p1_id: g });
  s.c("p2p_distance", { p1_id: arc.vertex_id, p2_id: arc.start_id, distance: 1.8 });
  s.c("p2p_distance", { p1_id: arc.vertex_id, p2_id: arc.end_id, distance: 2.4 });
});
kase("point_on_parabolic_arc", "point_on_parabolic_arc", (s) => {
  const a1 = s.arcOfParabola(0, 0, 0.5, 0, -1.5, 2);
  const p1 = s.get(a1);
  s.c("p2p_distance", { p1_id: p1.vertex_id, p2_id: p1.focus1_id, distance: 0.75 });
  s.c("p2p_angle", { p1_id: p1.vertex_id, p2_id: p1.focus1_id, angle: 0 });
  s.c("p2p_distance", { p1_id: p1.vertex_id, p2_id: p1.start_id, distance: 1.8 });
  s.c("p2p_distance", { p1_id: p1.vertex_id, p2_id: p1.end_id, distance: 2.4 });
  const q = s.point(1.5, 1.6);
  s.c("point_on_parabolic_arc", { p_id: q, e_id: a1 });
  s.c("coordinate_x", { p_id: q, x: 1.2 });
});
kase("equal_focus", "equal_focus", (s) => {
  const a1 = s.arcOfParabola(0, 0, 0.5, 0, -1.5, 2);
  const p1 = s.get(a1);
  s.c("p2p_distance", { p1_id: p1.vertex_id, p2_id: p1.focus1_id, distance: 0.75 });
  s.c("p2p_angle", { p1_id: p1.vertex_id, p2_id: p1.focus1_id, angle: 0 });
  const a2 = s.arcOfParabola(6, 0, 1, 0.5, -1.5, 2);
  const p2 = s.get(a2);
  s.c("p2p_angle", { p1_id: p2.vertex_id, p2_id: p2.focus1_id, angle: 0.5 });
  s.c("equal_focus", { a1_id: a1, a2_id: a2 });
  for (const p of [p1, p2]) {
    s.c("p2p_distance", { p1_id: p.vertex_id, p2_id: p.start_id, distance: 1.8 });
    s.c("p2p_distance", { p1_id: p.vertex_id, p2_id: p.end_id, distance: 2.4 });
  }
}, (primitives) => {
  const m = byIdOf(primitives);
  const [f1, f2] = primitives.filter((p) => p.type === "arc_of_parabola").map((p) => {
    const [v, f] = [m.get(p.vertex_id), m.get(p.focus1_id)];
    return hypot(f.x - v.x, f.y - v.y);
  });
  return Math.abs(f1 - f2);
}, "planegcs 1.3.0 faults on equal_focus (its wasm traps)");

// ── B-splines ─────────────────────────────────────────────────────────────
function bspline(s, poles, fixed) {
  const ids = poles.map(([x, y], k) => s.point(x, y, fixed?.includes(k)));
  const degree = 3;
  const pieces = poles.length - degree;
  const knots = Array.from({ length: pieces + 1 }, (_, k) => k);
  const mult = knots.map((_, k) => (k === 0 || k === pieces ? degree + 1 : 1));
  const b = s.add({ type: "bspline", pole_ids: ids, weights: poles.map(() => 1), knots, mult, degree, periodic: false });
  return [b, ids];
}
kase("bspline and its knots", ["bspline", "internal_alignment_knot_point"], (s) => {
  const [b] = bspline(s, [[0, 0], [1, 2], [3, 2.5], [4, 0], [6, 1]], [1, 2, 3]);
  const knots = [s.point(0.2, -0.1), s.point(2.9, 1.9), s.point(6.3, 1.2)];
  knots.forEach((p, k) => s.c("internal_alignment_knot_point", { b_id: b, p_id: p, knotindex: k }));
  s.c("coordinate_x", { p_id: knots[0], x: 0 });
  s.c("coordinate_y", { p_id: knots[0], y: 0 });
  s.c("coordinate_x", { p_id: knots[2], x: 6.5 });
  s.c("coordinate_y", { p_id: knots[2], y: 1 });
});
kase("tangent_at_bspline_knot, inside", "tangent_at_bspline_knot", (s) => {
  const [b, poles] = bspline(s, [[0, 0], [1, 2], [3, 2.5], [4, 0], [6, 1]], [0, 1, 2, 4]);
  s.c("coordinate_y", { p_id: poles[3], y: 0 });
  const knot = s.point(2.75, 1.75);
  s.c("internal_alignment_knot_point", { b_id: b, p_id: knot, knotindex: 1 });
  const far = s.point(4.5, 1.2);
  const l = s.add({ type: "line", p1_id: knot, p2_id: far });
  s.c("tangent_at_bspline_knot", { b_id: b, l_id: l, knotindex: 1 });
  s.c("p2p_distance", { p1_id: knot, p2_id: far, distance: 2 });
});
kase("tangent_at_bspline_knot, at an end", "tangent_at_bspline_knot", (s) => {
  const [b, poles] = bspline(s, [[0, 0], [1, 2], [3, 2.5], [4, 0]], [0, 1, 2, 3]);
  const l = s.line(4, 0, 5, -1);
  const [a, z] = s.ends(l);
  s.c("p2p_coincident", { p1_id: a, p2_id: poles[3] });
  s.c("tangent_at_bspline_knot", { b_id: b, l_id: l, knotindex: 1 });
  s.c("p2p_distance", { p1_id: a, p2_id: z, distance: 2 });
}, (primitives) => {
  // The line along the curve where it ends: from the last pole but one to the last.
  const m = byIdOf(primitives);
  const [p2, p3] = [m.get("3"), m.get("4")];
  const line = primitives.find((p) => p.type === "line");
  const [a, z] = [m.get(line.p1_id), m.get(line.p2_id)];
  const [dx, dy] = [p3.x - p2.x, p3.y - p2.y];
  const [ex, ey] = [z.x - a.x, z.y - a.y];
  return Math.abs(dx * ey - dy * ex) / hypot(dx, dy) / hypot(ex, ey);
}, "planegcs 1.3.0 fails it at an end knot (Failed)");
kase("point_on_bspline", "point_on_bspline", (s) => {
  const [b] = bspline(s, [[0, 0], [1, 2], [3, 2.5], [4, 0], [6, 1]], [0, 1, 2, 3, 4]);
  const p = s.point(3.5, 1);
  s.c("point_on_bspline", { p_id: p, b_id: b, pointparam: 1.5 });
});
kase("internal_alignment_bspline_control_point", "internal_alignment_bspline_control_point", (s) => {
  const [b] = bspline(s, [[0, 0], [1, 2], [3, 2.5], [4, 0]], [0, 1, 3]);
  // (its radius is the pole's weight)
  const c = s.circle(2.6, 2.2, 0.3);
  s.c("internal_alignment_bspline_control_point", { b_id: b, c_id: c, poleindex: 2, tag: 0 });
  s.c("coordinate_x", { p_id: s.get(c).c_id, x: 3 });
  s.c("coordinate_y", { p_id: s.get(c).c_id, y: 2.5 });
});

// ── Angles at points of curves, other forms ───────────────────────────────
kase("angle_via_two_points", "angle_via_two_points", (s) => {
  const l1 = s.line(0, 0, 4, 0, true);
  const l2 = s.line(5, 1, 7, 2.5);
  const [a, b] = s.ends(l2);
  s.c("coordinate_x", { p_id: a, x: 5 });
  s.c("coordinate_y", { p_id: a, y: 1 });
  s.c("angle_via_two_points", { crv1_id: l1, crv2_id: l2, p1_id: s.ends(l1)[1], p2_id: a, angle: 0.8 });
  s.c("p2p_distance", { p1_id: a, p2_id: b, distance: 2 });
});
kase("angle_via_point_and_param", "angle_via_point_and_param", (s) => {
  // At 30° round the circle (its parameter there π/6), as above.
  const c = s.circle(0, 0, 2, true);
  s.c("circle_radius", { c_id: c, radius: 2 });
  const l = s.line(1.7, 1.05, 0, 1.3);
  const [a] = s.ends(l);
  s.c("point_on_circle", { p_id: a, c_id: c });
  s.c("coordinate_y", { p_id: a, y: 1 });
  s.c("angle_via_point_and_param", { crv1_id: c, crv2_id: l, p_id: a, cparam: PI / 6, angle: PI / 3 });
  s.c("p2p_distance", { p1_id: a, p2_id: s.ends(l)[1], distance: 2 });
});
kase("internal_alignment_hyperbola_minor_diameter", "internal_alignment_hyperbola_minor_diameter", (s) => {
  const a = s.arcOfHyperbola(0, 0, 2, 1, 0.3, -1, 1);
  const h = s.get(a);
  s.c("p2p_distance", { p1_id: h.c_id, p2_id: h.focus1_id, distance: 2.4 });
  s.c("p2p_angle", { p1_id: h.c_id, p2_id: h.focus1_id, angle: 0.3 });
  s.c("p2p_distance", { p1_id: h.c_id, p2_id: h.start_id, distance: 2.6 });
  s.c("p2p_distance", { p1_id: h.c_id, p2_id: h.end_id, distance: 2.6 });
  s.c("internal_alignment_hyperbola_minor_diameter", { e_id: a, p1_id: s.point(-0.4, 1.1), p2_id: s.point(0.2, -0.8) });
});
kase("angle_via_point_and_two_params", "angle_via_point_and_two_params", (s) => {
  const c = s.circle(0, 0, 2, true);
  s.c("circle_radius", { c_id: c, radius: 2 });
  const l = s.line(1.7, 1.05, 0, 1.3);
  const [a] = s.ends(l);
  s.c("point_on_circle", { p_id: a, c_id: c });
  s.c("coordinate_y", { p_id: a, y: 1 });
  s.c("angle_via_point_and_two_params", { crv1_id: c, crv2_id: l, p_id: a, cparam1: PI / 6, cparam2: 0, angle: PI / 3 });
  s.c("p2p_distance", { p1_id: a, p2_id: s.ends(l)[1], distance: 2 });
});
