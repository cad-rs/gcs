"""A geometric constraint solver: 2D sketches built, solved, diagnosed and
dragged a call at a time (`Sketch`), and JSON requests for the other families
(`request`).

What is more than a number goes in and comes out as the dicts and lists of the
JSON of `gcs::interchange`: a point is `{"LineStart": 3}`, a constraint
`{"PointDistance": {"p1": {"Point": 0}, "p2": {"Point": 1}, "distance": 5}}`.
The types below say which; they are what the solver's own Rust types are
written as. A call given what does not fit the sketch raises `ValueError` with
what is wrong, and changes nothing.
"""

from typing import Any, Dict, List, Literal, Optional, TypedDict

from ._gcs import Drag, Sketch, agent_schema, request, schema

__all__ = [
    "Addition",
    "Conflict",
    "Constraint",
    "ConstraintStatus",
    "Diagnosis",
    "Drag",
    "DragFrame",
    "EntityKind",
    "EntityStatus",
    "PointRef",
    "Renumbering",
    "Sketch",
    "SolveOptions",
    "SolveResult",
    "SolveStatus",
    "Status",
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
