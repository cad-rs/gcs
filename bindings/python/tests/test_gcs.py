"""The Python binding: a sketch built, solved, diagnosed and dragged through the
typed `Sketch`, what does not fit it refused, and one solved through `request`
(the 3D sketch and the assembly are `test_space_assembly.py`'s).
Made and run as the module docs of `bindings/python/src/lib.rs` say."""

import json
import math

import pytest

import gcs


def rectangle():
    """A rectangle from four lines, its lower left corner held at the origin and
    its width 4: free to grow upward. The sketch, its right side and the index
    of its width."""
    sk = gcs.Sketch()
    bottom = sk.add_line(0, 0, 4, 0)
    right = sk.add_line(4, 0, 4.2, 3)
    top = sk.add_line(4.2, 3, 0.1, 3.1)
    left = sk.add_line(0.1, 3.1, 0, 0)
    for a, b in [(bottom, right), (right, top), (top, left), (left, bottom)]:
        sk.add_constraint({"Coincident": [sk.line_end(a), sk.line_start(b)]})
    for line in (bottom, top):
        sk.add_constraint({"Horizontal": line})
    for line in (right, left):
        sk.add_constraint({"Vertical": line})
    sk.add_constraint({"Fixed": {"point": sk.line_start(bottom), "x": 0, "y": 0}})
    width = sk.add_constraint({"LineLength": {"line": bottom, "length": 4}})
    return sk, right, width


def test_a_rectangle_is_built_solved_diagnosed_and_dragged():
    sk, right, width = rectangle()
    assert sk.constraint_count == 10
    assert sk.line_end(right) == {"LineEnd": right}
    solved = sk.solve()
    assert solved["converged"] and solved["status"] == "Converged"
    assert sk.dof() == 1
    assert sk.diagnose()["dof"] == 1
    assert len(sk.status()["constraints"]) == 10
    assert sk.entity_kind(right) == "Line"
    # The top held takes its last freedom; let go, it is free again.
    sk.fix_entity(2)
    assert sk.dof() == 0
    sk.unfix_entity(2)
    assert sk.dof() == 1

    corner = sk.line_end(right)
    drag = sk.begin_drag([corner], budget=30)
    assert drag.handles == [corner]
    for step in range(1, 11):
        frame = sk.drag_to(drag, [(4, 3 + 0.2 * step)])
    assert frame["reached"], frame
    assert sk.end_drag(drag)["converged"]
    x, y = sk.point_coords(corner)
    assert abs(x - 4) < 1e-9 and abs(y - 5) < 1e-6

    sk.set_constraint_value(width, 6)
    assert sk.constraint_value(width) == 6
    assert sk.solve({"tolerance": 1e-12})["converged"]
    assert abs(sk.measure(width) - 6) < 1e-9
    assert sk.would_add({"LineLength": {"line": 2, "length": 6}})["verdict"] == "Redundant"

    again = gcs.Sketch.from_json(sk.to_json())
    assert again.params() == sk.params()
    assert again.dof() == 1


@pytest.mark.parametrize(
    "call, said",
    [
        (lambda sk: sk.add_point(math.nan, 0), "not a finite number"),
        (lambda sk: sk.line_start(99), "there is no entity 99"),
        (lambda sk: sk.add_constraint({"Radius": {"circle": 1, "radius": 1}}), "refers to entity 1, a Line"),
        (lambda sk: sk.add_constraint({"NoSuchThing": 3}), "a constraint: unknown variant"),
        (lambda sk: sk.set_constraint_value(0, 1), "has no value to set"),
        (lambda sk: sk.set_constraint_limits(9, (2, 1)), "limits from 2 to 1"),
        (lambda sk: sk.begin_drag([]), "a drag of no point"),
        (lambda sk: sk.drag_to(sk.begin_drag([{"LineEnd": 1}]), [(1, 2), (3, 4)]), "2 cursors for 1 handles"),
        (lambda sk: gcs.Sketch.from_json("{"), "EOF while parsing"),
    ],
)
def test_what_does_not_fit_is_refused_and_changes_nothing(call, said):
    sk, _, _ = rectangle()
    before = sk.params()
    with pytest.raises(ValueError, match=said):
        call(sk)
    assert sk.params() == before
    assert sk.constraint_count == 10
    assert sk.solve()["converged"]


def test_pieces_of_conics_are_built_and_solved():
    sk = gcs.Sketch()
    arc = sk.add_ellipse_arc(0, 0, 3, 0, 2, 0, 1)
    h = sk.add_hyperbola_arc(0, 0, 3, 0, 4, -1, 1)
    p = sk.add_parabola_arc(0, 0, 0.2, 1.3, -2, 2)
    assert [sk.entity_kind(e) for e in (arc, h, p)] == ["EllipseArc", "HyperbolaArc", "ParabolaArc"]
    hx, hy = sk.point_coords({"Focus": h})
    assert abs(hx - 5) < 1e-12 and abs(hy) < 1e-12
    sk.add_constraint({"Fixed": {"point": {"Vertex": p}, "x": 0, "y": 0}})
    sk.add_constraint({"VerticalPoints": [{"Vertex": p}, {"Focus": p}]})
    on = sk.add_contact(p, 4, 4)
    sk.add_constraint({"Fixed": {"point": {"OnCurve": on}, "x": 4, "y": 4}})
    assert sk.solve()["converged"]
    fx, fy = sk.point_coords({"Focus": p})
    assert abs(fx) < 1e-9 and abs(fy - 1) < 1e-9
    with pytest.raises(ValueError):
        sk.add_parabola_arc(0, 0, 1, math.nan, 0, 1)


def test_a_flip_and_a_help_point_answer_none_where_there_is_nothing_to_do():
    sk, _, _ = rectangle()
    # A coincidence has no side to flip to.
    assert sk.flip(0) is None
    sk.solve()
    assert sk.solve_near({"LineEnd": 1}, 4, 7)["converged"]


def test_what_was_removed_is_taken_out():
    sk = gcs.Sketch()
    gone = sk.add_point(5, 5)
    line = sk.add_line(0, 0, 1, 0)
    flat = sk.add_constraint({"Horizontal": line})
    sk.set_entity_name(line, "base")
    sk.set_constraint_name(flat, "flat")
    with pytest.raises(ValueError, match="the name is taken"):
        sk.set_entity_name(gone, "base")
    sk.remove_entity(gone)
    assert sk.compact() == {"entities": [None, 0], "constraints": [0]}
    assert sk.entity_count == 1
    assert sk.constraint(0) == {"Horizontal": 0}
    # The names are kept, under the new numbers.
    assert (sk.entity_named("base"), sk.entity_name(0)) == (0, "base")
    assert (sk.constraint_named("flat"), sk.constraint_name(0)) == (0, "flat")
    assert sk.entity_named("gone") is None
    assert gcs.Sketch.from_json(sk.to_json()).entity_named("base") == 0


def test_a_request_is_answered():
    sketch = {
        "params": [0.0, 0.0, 3.0, 1.0],
        "fixed": [False] * 4,
        "entities": [
            {"kind": "Point", "param_start": 0, "on": None, "spline": None},
            {"kind": "Point", "param_start": 2, "on": None, "spline": None},
        ],
        "constraints": [
            {"Fixed": {"point": {"Point": 0}, "x": 0.0, "y": 0.0}},
            {"PointDistance": {"p1": {"Point": 0}, "p2": {"Point": 1}, "distance": 5.0}},
        ],
    }
    asked = {
        "format": "gcs",
        "version": 1,
        "request": "solve",
        "model": {"family": "sketch", "sketch": sketch},
        "call": {"call": "solve", "options": {}},
    }
    answer = json.loads(gcs.request(json.dumps(asked)))
    assert answer["answer"] == "solved", answer
    _, _, x, y = answer["model"]["sketch"]["params"]
    assert abs(math.hypot(x, y) - 5) < 1e-9
    assert json.loads(gcs.request("{"))["answer"] == "error"


def test_a_sketch_is_edited_and_asked_about_by_name():
    def ask(body):
        return json.loads(gcs.request(json.dumps({"format": "gcs", "version": 1, **body})))

    built = ask({"request": "edit", "edits": [
        {"edit": "add_point", "name": "p", "x": 0, "y": 0},
        {"edit": "add_point", "name": "q", "x": 3, "y": 1},
        {"edit": "fix", "entity": "p"},
        {"edit": "constrain", "name": "d", "constraint": {
            "PointDistance": {"p1": {"Point": "p"}, "p2": {"Point": "q"}, "distance": 5}}},
        {"edit": "solve"},
    ]})
    assert built["answer"] == "edited", built
    assert built["results"][3] == {"constraint": "d"}
    asked = ask({"request": "query", "model": built["model"], "queries": [
        {"query": "measure", "constraint": "d"}, {"query": "freedoms"}]})
    assert abs(asked["results"][0] - 5) < 1e-9
    assert [f["entity"] for f in asked["results"][1]] == ["q"]
    wrong = ask({"request": "edit", "edits": [{"edit": "fix", "entity": "nowhere"}]})
    assert (wrong["answer"], wrong["at"]) == ("error", 0)


def test_derivatives_and_variants():
    sk = gcs.Sketch()
    p = sk.add_point(0, 0)
    q = sk.add_point(3, 4)
    sk.fix_entity(p)
    d = sk.add_constraint({"PointDistance": {"p1": {"Point": p}, "p2": {"Point": q}, "distance": 5}})
    sk.add_constraint({"VerticalPoints": [{"Point": p}, {"Point": q}]})
    assert sk.solve()["converged"]
    by = sk.derivatives()
    # q is straight above p, 5 away: its x is held by the vertical, its y
    # moves one for one with the distance; p is held.
    assert by[:3] == [[], [], []]
    ((c, slope),) = by[3]
    assert c == d and abs(slope - 1) < 1e-9
    solved = sk.solve_variants([[(d, 6.0)], [(d, 7.5)]])
    assert [r["converged"] for r, _ in solved] == [True, True]
    assert abs(solved[1][1][3] - 7.5) < 1e-9
    with pytest.raises(ValueError, match="no value to give"):
        sk.solve_variants([[(1, 2.0)]])


def test_the_other_solution():
    sk = gcs.Sketch()
    a, d = sk.add_point(0, 0), sk.add_point(4, 0)
    b, c = sk.add_point(0.6, 0.8), sk.add_point(3, 2)
    for held in (a, b, d):
        sk.fix_entity(held)
    sk.add_constraint({"PointDistance": {"p1": {"Point": b}, "p2": {"Point": c}, "distance": 3.5}})
    sk.add_constraint({"PointDistance": {"p1": {"Point": c}, "p2": {"Point": d}, "distance": 2.5}})
    assert sk.solve()["converged"]
    (other,) = sk.alternatives()
    assert other["params"][7] < 0 < sk.params()[7]
    assert other["distance"] > 0
