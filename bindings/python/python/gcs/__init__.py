"""A geometric constraint solver: a model of each family built, solved,
diagnosed and moved a call at a time — a 2D sketch (`Sketch`), a 3D sketch with
its workplanes (`SpaceSketch`), an assembly of rigid bodies (`Assembly`, driven
and dragged by a `Motion`) — and JSON requests by name for all three
(`request`), which each class also takes one edit or query at a time (`edit`,
`query`).

What is more than a number goes in and comes out as the dicts and lists of the
JSON of `gcs::interchange`: a point is `{"LineStart": 3}`, a constraint
`{"PointDistance": {"p1": {"Point": 0}, "p2": {"Point": 1}, "distance": 5}}`.
The types below say which; they are what the solver's own Rust types are
written as. A call given what does not fit the sketch raises `ValueError` with
what is wrong, and changes nothing.
"""

from typing import Any, Dict, List, Literal, Optional, Sequence, Tuple, TypedDict, Union

from ._gcs import (
    Assembly,
    Drag,
    Motion,
    Sketch,
    SpaceDrag,
    SpaceSketch,
    agent_schema,
    request,
    schema,
)

__all__ = [
    "Addition",
    "Assembly",
    "AssemblyConstraint",
    "AssemblyRenumbering",
    "Conflict",
    "Constraint",
    "ConstraintStatus",
    "Cursor",
    "Diagnosis",
    "Drag",
    "DragFrame",
    "DriveFrame",
    "EntityKind",
    "EntityStatus",
    "Motion",
    "PointRef",
    "Pose",
    "PoseSolveOptions",
    "PoseSolveResult",
    "Renumbering",
    "Sketch",
    "SolveOptions",
    "SolveResult",
    "SolveStatus",
    "SpaceConstraint",
    "SpaceDrag",
    "SpaceEntityKind",
    "SpacePointRef",
    "SpaceRenumbering",
    "SpaceSketch",
    "Status",
    "Vec3",
    "WorkplaneAt",
    "agent_schema",
    "request",
    "schema",
]

#: A point of a sketch: which entity, and which of its points, as
#: `{"Point": 0}`, `{"LineEnd": 2}`, `{"Control": {"spline": 4, "index": 1}}`.
PointRef = Dict[str, Any]
#: A constraint, its kind and what it is on, as `{"Horizontal": 3}`,
#: `{"Coincident": [{"LineEnd": 0}, {"LineStart": 1}]}` or
#: `{"PointDistance": {"p1": {"Point": 0}, "p2": {"Point": 1}, "distance": 5}}`.
Constraint = Dict[str, Any]
#: A point, or a direction, in space: `(x, y, z)` (a list will do).
Vec3 = Union[Tuple[float, float, float], Sequence[float]]
#: A point of a 3D sketch, as `{"LineEnd": 2}`, `{"SphereCenter": 4}`, or of
#: the sketch on a workplane, `{"OnWorkplane": {"workplane": 0, "point":
#: {"Point": 3}}}`.
SpacePointRef = Dict[str, Any]
#: A constraint of a 3D sketch, as `{"LineLength": {"line": 2, "length": 5}}`
#: or `{"PointOnPlane": {"point": {"Point": 0}, "plane": 1}}`.
SpaceConstraint = Dict[str, Any]
#: A constraint of an assembly, as `{"Joint": {"body1": 0, "frame1": {"origin":
#: [0, 0, 0], "rotation": [0, 0, 0, 1]}, "body2": 1, "frame2": {...}, "joint":
#: "Revolute"}}` or `{"Drive": {"joint": 2, "coordinate": "Angle", "value":
#: 0.5}}`.
AssemblyConstraint = Dict[str, Any]
#: Where a handle or a grip of a drag in space is to go: a point `(x, y, z)`, or
#: `{"On": {"origin": [x, y, z], "direction": [x, y, z]}}`, the line under a
#: pixel of a view (how far along it is then up to the model).
Cursor = Union[Tuple[float, float, float], Sequence[float], Dict[str, Any]]

EntityKind = Literal[
    "Point", "Line", "Circle", "Arc", "Ellipse", "EllipseArc", "HyperbolaArc", "ParabolaArc",
    "Spline", "Offset", "Contact", "Variable",
]
SolveStatus = Literal[
    "Converged", "ConvergedToPrecision", "ConvergedRedundant", "BranchFlip", "MaxIterations",
    "Interrupted", "Stalled", "Singular", "Diverged",
]
ConstraintStatus = Literal[
    "Met", "Singular", "Redundant", "PartiallyRedundant", "Unmet", "Conflicting",
    "Inactive",
]
SpaceEntityKind = Literal[
    "SpacePoint", "SpaceLine", "Plane", "Sphere", "Cylinder", "SpaceCircle", "SpaceArc",
    "SpaceSpline", "Cone", "Torus", "Variable", "Frame",
]
EntityStatus = Literal[
    "WellDefined", "UnderDefined", "Singular", "OverDefined", "Unsolved", "Conflicting",
]


class SolveOptions(TypedDict, total=False):
    """What is not given is the default: 1e-10, 100, "Restore", 0 (`restarts`:
    how many times a solve that does not converge is started again from
    elsewhere)."""

    tolerance: float
    max_iterations: int
    on_failure: Literal["Restore", "KeepLast"]
    restarts: int


class SolveResult(TypedDict):
    """What a solve came to."""

    converged: bool
    residual: float
    iterations: int
    status: SolveStatus
    satisfied_level: int


class DragFrame(TypedDict):
    """What a frame of a drag came to."""

    status: SolveStatus
    residual: float
    iterations: int
    tracking_error: float
    reached: bool


class Diagnosis(TypedDict):
    """What is free, redundant and conflicting, by constraint index."""

    dof: int
    rank: int
    redundant: List[int]
    conflicting: List[int]
    partially_redundant: List[int]
    dependency_groups: List[List[int]]


class Status(TypedDict):
    """How each entity and constraint stands."""

    dof: int
    entities: List[Optional[EntityStatus]]
    constraints: List[ConstraintStatus]
    dependency_groups: List[List[int]]


class Conflict(TypedDict):
    """A set of constraints that conflict."""

    constraints: List[int]


class Renumbering(TypedDict):
    """Per old entity id and constraint index: the new one, `None` for what is
    gone (what `Sketch.compact` did)."""

    entities: List[Optional[int]]
    constraints: List[Optional[int]]


class Addition(TypedDict):
    """What adding a constraint would do."""

    verdict: Literal["Independent", "Redundant", "PartiallyRedundant", "Conflicting"]
    removes: int


class SpaceRenumbering(TypedDict):
    """What `SpaceSketch.compact` did: of the 3D sketch, and of the sketch on
    each workplane."""

    sketch: Renumbering
    workplanes: List[Renumbering]


class WorkplaneAt(TypedDict):
    """Where a workplane is: the origin and the directions of the x and the y
    of its sketch; the entity of its frame, for one that moves; its name."""

    origin: List[float]
    axes: List[List[float]]
    frame: Optional[int]
    name: Optional[str]


class Pose(TypedDict):
    """Where a body is, and how it is turned: the quaternion `[x, y, z, w]`."""

    position: List[float]
    rotation: List[float]


class PoseSolveOptions(TypedDict, total=False):
    """What is not given is the default: 1e-10, 100, 1, 1e-10, "Restore", 0."""

    tolerance: float
    max_iterations: int
    damping: float
    lm_lambda: float
    on_failure: Literal["Restore", "KeepLast"]
    restarts: int


class PoseSolveResult(TypedDict):
    """What a solve of an assembly came to."""

    converged: bool
    status: SolveStatus
    iterations: int
    residual: float


class DriveFrame(TypedDict):
    """What a frame of a motion by drives came to: whether the values are
    those asked for, and the values as they are, in the order asked."""

    reached: bool
    values: List[float]
    status: SolveStatus
    residual: float
    iterations: int


class AssemblyRenumbering(TypedDict):
    """Per old body and constraint: the new one, `None` for what is gone (what
    `Assembly.compact` did)."""

    bodies: List[Optional[int]]
    constraints: List[Optional[int]]
