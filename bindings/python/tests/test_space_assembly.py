"""The typed 3D sketch and assembly of the Python binding (C-40): a post built,
solved and dragged through `SpaceSketch`, a workplane edited by name; a hinged
arm built through `Assembly`, driven and dragged by a `Motion`; what does not
fit either refused and nothing changed; every class taking one edit or query
of a request at a time."""

import json
import math

import pytest

import gcs


def post():
    """A post of height 5 standing upright on a held floor at a held spot: the
    sketch, the post and the index of its height."""
    sk = gcs.SpaceSketch()
    floor = sk.add_plane((0, 0, 0), (0, 0, 1))
    sk.fix_entity(floor)
    spot = sk.add_point((1, 2, 0))
    sk.fix_entity(spot)
    line = sk.add_line((1.1, 2.2, 0.3), (1.5, 1.8, 4))
    sk.add_constraint({"Coincident": [{"LineStart": line}, {"Point": spot}]})
    sk.add_constraint({"LinePerpendicularPlane": {"line": line, "plane": floor}})
    height = sk.add_constraint({"LineLength": {"line": line, "length": 5}})
    sk.set_entity_name(line, "post")
    sk.set_constraint_name(height, "height")
    return sk, line, height


def test_a_post_is_built_solved_diagnosed_and_dragged():
    sk, line, height = post()
    assert sk.solve()["converged"]
    assert sk.dof() == 0
    assert sk.diagnose()["dof"] == 0
    assert sk.entity_kind(line) == "SpaceLine"
    x, y, z = sk.point_coords({"LineEnd": line})
    assert math.dist((x, y, z), (1, 2, 5)) < 1e-9
    assert sk.measure(height) == pytest.approx(5)
    assert sk.would_add({"LineLength": {"line": line, "length": 5}})["verdict"] == "Redundant"

    # Its height let go, its top is dragged up: it stays upright on its spot.
    sk.remove_constraint(height)
    assert sk.dof() == 1
    top = {"LineEnd": line}
    drag = sk.begin_drag([top], budget=30)
    assert drag.handles == [top]
    for step in range(1, 11):
        frame = sk.drag_to(drag, [(1.5, 2, 5 + 0.2 * step)])
    assert frame["status"] in ("Converged", "ConvergedToPrecision"), frame
    assert sk.end_drag(drag)["converged"]
    assert math.dist(sk.point_coords(top), (1, 2, 7)) < 1e-6

    again = gcs.SpaceSketch.from_json(sk.to_json())
    assert again.params() == sk.params()
    assert again.entity_named("post") == line


def test_a_workplane_is_added_and_its_sketch_edited_by_name():
    sk = gcs.SpaceSketch()
    w = sk.add_workplane((0, 0, 2), (0, 0, 1), x_axis=(1, 0, 0))
    assert (w, sk.workplane_count) == (0, 1)
    made = sk.edit({"edit": "workplane", "workplane": w, "edits": [
        {"edit": "add_point", "name": "c", "x": 1, "y": 3}]})
    assert made["results"][0] == {"entity": "c"}
    c = {"OnWorkplane": {"workplane": w, "point": {"Point": 0}}}
    assert sk.point_coords(c) == (1, 3, 2)
    assert sk.workplane_at(w) == {
        "origin": [0, 0, 2], "axes": [[1, 0, 0], [0, 1, 0]], "frame": None, "name": None}
    sk.set_workplane_name(w, "deck")
    assert (sk.workplane_named("deck"), sk.workplane_name(w)) == (w, "deck")
    frame = sk.free_workplane(w)
    floor = sk.add_plane((0, 0, 0), (0, 0, 1))
    sk.fix_entity(floor)
    sk.add_constraint({"PointPlaneDistance": {"point": c, "plane": floor, "distance": 5}})
    assert sk.solve()["converged"]
    assert sk.point_coords(c)[2] == pytest.approx(5)
    assert sk.workplane_at(w)["frame"] == frame
    plane = sk.workplane_sketch(w)
    assert isinstance(plane, gcs.Sketch) and plane.entity_named("c") == 0
    described = sk.query({"query": "describe"})
    assert described["workplanes"][0]["entities"][0]["entity"] == "c"


@pytest.mark.parametrize(
    "call, said",
    [
        (lambda sk: sk.add_point((math.nan, 0, 0)), "not a finite number"),
        (lambda sk: sk.add_point((0, 0)), "three numbers"),
        (lambda sk: sk.add_plane((0, 0, 0), (0, 0, 0)), "along no direction"),
        (lambda sk: sk.add_spline([(0, 0, 0)] * 3), "four or more"),
        (lambda sk: sk.add_constraint({"LineLength": {"line": 0, "length": 1}}), "a Plane"),
        (lambda sk: sk.point_coords({"SphereCenter": 2}), "is a SpaceLine"),
        (lambda sk: sk.set_constraint_value(0, 1), "has no value to set"),
        (lambda sk: sk.free_workplane(0), "there is no workplane 0"),
        (lambda sk: sk.drag_to(sk.begin_drag([{"LineEnd": 2}]), []), "0 cursors for 1 handles"),
        (lambda sk: sk.edit({"edit": "add_point", "name": "post", "at": [0, 0, 0]}), "taken"),
        (lambda sk: sk.query({"query": "nothing"}), "unknown variant"),
    ],
)
def test_what_does_not_fit_a_3d_sketch_is_refused_and_changes_nothing(call, said):
    sk, _, _ = post()
    sk.solve()
    before = sk.to_json()
    with pytest.raises(ValueError, match=said):
        call(sk)
    assert sk.to_json() == before


FRAME = {"origin": [0, 0, 0], "rotation": [0, 0, 0, 1]}


def hinge():
    """A base held where it is and an arm hinged to it at the origin, its motor
    at half a radian: the assembly, the arm and the motor."""
    asm = gcs.Assembly()
    base = asm.add_body()
    arm = asm.add_body((0.1, -0.2, 0.05), (0.02, 0, 0.1, 1))
    asm.ground(base)
    joint = asm.add_constraint({"Joint": {"body1": base, "frame1": FRAME, "body2": arm,
                                          "frame2": FRAME, "joint": "Revolute"}})
    motor = asm.add_constraint({"Drive": {"joint": joint, "coordinate": "Angle", "value": 0.5}})
    assert asm.solve()["converged"]
    return asm, arm, motor


def x_axis(asm, arm):
    """Where the arm's own x axis is turned to."""
    x, y, z, w = asm.pose(arm)["rotation"]
    # The quaternion's turn of (1, 0, 0).
    return (1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y))


def test_an_arm_is_built_driven_and_dragged():
    asm, arm, motor = hinge()
    assert asm.dof() == 0
    assert asm.status()["constraints"] == ["Met"] * 3
    assert math.dist(x_axis(asm, arm), (math.cos(0.5), math.sin(0.5), 0)) < 1e-9

    motion = asm.begin_motion()
    to = 0.5 + math.pi / 2
    frame = asm.drive_to(motion, [(motor, to)])
    assert frame["reached"] and frame["values"] == [pytest.approx(to)], frame
    assert math.dist(x_axis(asm, arm), (math.cos(to), math.sin(to), 0)) < 1e-9
    assert asm.constraint_value(motor) == pytest.approx(to)

    # The motor off, the motion is of the assembly as it was.
    asm.set_constraint_enabled(motor, False)
    with pytest.raises(ValueError, match="begin another"):
        asm.drag_to(motion, [(arm, (2, 0, 0))], [(0, 2, 0)])
    motion = asm.begin_motion()
    for k in range(1, 13):
        a = to + k * (math.pi / 2) / 12
        frame = asm.drag_to(motion, [(arm, (2, 0, 0))], [(2 * math.cos(a), 2 * math.sin(a), 0)])
        assert frame["reached"], frame
    a = to + math.pi / 2
    assert math.dist(x_axis(asm, arm), (math.cos(a), math.sin(a), 0)) < 1e-6

    again = gcs.Assembly.from_json(asm.to_json())
    assert again.pose(arm) == asm.pose(arm)


def test_an_assembly_takes_edits_and_queries_by_name():
    asm, arm, motor = hinge()
    asm.set_body_name(arm, "arm")
    asm.set_constraint_name(motor, "motor")
    made = asm.edit({"edit": "drive", "frames": [[{"constraint": "motor", "value": 1.0}]]})
    assert made["frames"][0]["reached"]
    assert asm.measure(motor) == pytest.approx(1.0)
    assert asm.query({"query": "advise"}) == []
    assert asm.query({"query": "dof"}) == asm.dof()
    with pytest.raises(ValueError, match="taken"):
        asm.edit({"edit": "add_body", "name": "arm"})
    assert asm.body_count == 2


@pytest.mark.parametrize(
    "call, said",
    [
        (lambda asm: asm.add_body(rotation=(0, 0, 0, 0)), "no length"),
        (lambda asm: asm.add_body(scale=0), "0 times as large"),
        (lambda asm: asm.place(9, position=(0, 0, 0)), "there is no body 9"),
        (lambda asm: asm.add_constraint({"Distance": {"body1": 1, "point1": [0, 0, 0], "body2": 9,
                                                      "point2": [0, 0, 0], "distance": 1}}), "9"),
        (lambda asm: asm.set_constraint_value(0, 1), "has no value to set"),
        (lambda asm: asm.drive_to(asm.begin_motion(), [(0, 1)]), "no enforced constraint"),
        (lambda asm: asm.drag_to(asm.begin_motion(), [(1, (2, 0, 0))], []), "0 cursors for 1 grips"),
    ],
)
def test_what_does_not_fit_an_assembly_is_refused_and_changes_nothing(call, said):
    asm, _, _ = hinge()
    before = asm.to_json()
    with pytest.raises(ValueError, match=said):
        call(asm)
    assert asm.to_json() == before


def test_a_2d_sketch_takes_what_it_has_no_call_for_by_name():
    sk = gcs.Sketch()
    made = sk.edit({"edit": "add_spline_through", "name": "s", "degree": 3,
                    "points": [[0, 0], [1, 2], [3, 1], [4, 3]]})
    assert made["entity"] == "s"
    count = sk.entity_count
    with pytest.raises(ValueError, match="taken"):
        sk.edit({"edit": "add_point", "name": "s", "x": 0, "y": 0})
    assert sk.entity_count == count
    assert sk.query({"query": "dof"}) == sk.dof()
    assert json.loads(sk.to_json())["model"]["family"] == "sketch"
