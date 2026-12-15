"""An MCP server of the solver: an agent builds, solves and asks about 2D
sketches through it, calling everything by name.

    python -m gcs.mcp

It speaks the Model Context Protocol over standard input and output (JSON-RPC
2.0, a message a line) and needs nothing but this package. It holds sketches
by name for as long as it runs. Its tools:

- ``new_sketch``: an empty sketch of a name.
- ``edit_sketch``: a list of edits of a sketch (add, constrain, remove, set a
  value, name, solve, flip, ...), made whole or not at all.
- ``query_sketch``: a list of questions (describe, diagnose, conflicts,
  freedoms, would_add, measure, sensitivities, auto_dimensions, ...).
- ``constraint_kinds``: every kind of constraint there is, with its fields.
- ``get_document`` and ``load_document``: a sketch as a document of the
  interchange format, out and in.
- ``list_sketches``.

The edits and queries are those of ``gcs.request`` (see ``gcs_host::agent``):
an entity or a constraint is called by its name or its number, in a
constraint every text is the name of an entity, and the answers call by name
what has one.
"""

import json
import sys
from typing import Any, Callable, Dict, List, Optional, TextIO

from ._gcs import agent_schema, request, schema

#: How long a solve that is given no time takes at most, in seconds.
SOLVE_SECONDS = 30.0

#: The versions of the protocol this speaks, the newest first.
PROTOCOL_VERSIONS = ["2025-06-18", "2025-03-26", "2024-11-05"]

INSTRUCTIONS = """\
A geometric constraint solver for 2D sketches. Make a sketch (new_sketch), add
geometry and constraints to it by name (edit_sketch: add_point, add_line,
add_circle, add_arc, constrain, ...; give everything a name and call it by its
name), solve it (the edit "solve"), and ask about it (query_sketch: describe,
diagnose, conflicts, freedoms, advise). A sketch is fully defined when "dof" is
0. When something is wrong (a solve does not converge, a constraint is
redundant, the sketch can still move), ask "advise": each problem with its
cause and its fixes, each fix an edit to pass to edit_sketch as it is.
Geometry drawn roughly (corners nearly joined, lines nearly level) is made
what it nearly is by the edit "infer"; the query "infer" shows first what it
would add, and each relation it adds can be taken out by itself.
constraint_kinds lists every constraint there is."""


class Server:
    """The sketches, and the answers to the calls of an MCP client."""

    def __init__(self) -> None:
        #: The model of each sketch, by name (none: empty, never edited).
        self.sketches: Dict[str, Optional[Dict[str, Any]]] = {}
        agent = json.loads(agent_schema())
        self.tools: Dict[str, Dict[str, Any]] = {
            "new_sketch": {
                "description": "Make an empty 2D sketch of the name `sketch`.",
                "inputSchema": _object({"sketch": _name()}),
                "call": self.new_sketch,
            },
            "edit_sketch": {
                "description": (
                    "Make a list of edits to a sketch, in order: whole, or (if "
                    "one cannot be made) not at all, the answer saying which "
                    "edit (`at`) and why. Each edit's answer is in `results`: "
                    "what was added and what it is called, what a solve came "
                    "to. Give what you add a `name`, and call it by that name: "
                    "in a constraint every text is the name of an entity. With "
                    "`queries`, they are asked of the sketch as the edits leave "
                    "it, and answered in `answers`: add, solve and diagnose in "
                    "one call."
                ),
                "inputSchema": _with_queries(_list_of(agent["edit"], "edits"), agent["query"]),
                "call": self.edit_sketch,
            },
            "query_sketch": {
                "description": (
                    "Ask a list of questions about a sketch; the answers, in "
                    "order, in `results`, everything called by its name."
                ),
                "inputSchema": _list_of(agent["query"], "queries"),
                "call": self.query_sketch,
            },
            "constraint_kinds": {
                "description": (
                    "Every kind of constraint, with its fields and what it "
                    "asks for, as `constrain` takes it; and every kind of point "
                    "(a PointRef) a constraint takes."
                ),
                "inputSchema": _object({}),
                "call": self.constraint_kinds,
            },
            "get_document": {
                "description": "A sketch as a document of the interchange format.",
                "inputSchema": _object({"sketch": _name()}),
                "call": self.get_document,
            },
            "load_document": {
                "description": (
                    "Hold the 2D sketch of a document of the interchange "
                    "format as the sketch of the name `sketch`."
                ),
                "inputSchema": _object(
                    {"sketch": _name(), "document": {"type": "object"}}
                ),
                "call": self.load_document,
            },
            "list_sketches": {
                "description": "The names of the sketches held.",
                "inputSchema": _object({}),
                "call": self.list_sketches,
            },
        }

    # ── The tools ────────────────────────────────────────────────────────────

    def new_sketch(self, args: Dict[str, Any]) -> Any:
        name = args["sketch"]
        if name in self.sketches:
            raise ToolError(f"there is a sketch {name!r} already")
        self.sketches[name] = None
        return {"sketch": name}

    def edit_sketch(self, args: Dict[str, Any]) -> Any:
        name = args["sketch"]
        # A solve that is given no time takes at most SOLVE_SECONDS: an agent
        # waits for this server, and a sketch that does not solve is to say so.
        edits = [
            dict(e, seconds=SOLVE_SECONDS)
            if isinstance(e, dict) and e.get("edit") == "solve" and "seconds" not in e
            else e
            for e in args["edits"]
        ]
        asked: Dict[str, Any] = {"request": "edit", "edits": edits}
        model = self._model(name)
        if model is not None:
            asked["model"] = model
        answer = _ask(asked)
        self.sketches[name] = answer["model"]
        out = {"results": answer["results"]}
        if args.get("queries"):
            queried = _ask(
                {"request": "query", "model": answer["model"], "queries": args["queries"]}
            )
            out["answers"] = queried["results"]
        return out

    def query_sketch(self, args: Dict[str, Any]) -> Any:
        model = self._model(args["sketch"])
        if model is None:
            model = _ask({"request": "edit", "edits": []})["model"]
        answer = _ask({"request": "query", "model": model, "queries": args["queries"]})
        return {"results": answer["results"]}

    def constraint_kinds(self, args: Dict[str, Any]) -> Any:
        document = json.loads(schema("document"))
        kinds = []
        for kind in document["$defs"]["Constraint"]["oneOf"]:
            (name,) = kind["required"]
            kinds.append(
                {
                    "kind": name,
                    "what": kind.get("description", ""),
                    "fields": _fields(kind["properties"][name], document["$defs"]),
                }
            )
        points = [
            {"point": p["required"][0], "what": p.get("description", "")}
            for p in document["$defs"]["PointRef"]["oneOf"]
        ]
        return {"kinds": kinds, "points": points}

    def get_document(self, args: Dict[str, Any]) -> Any:
        model = self._model(args["sketch"])
        if model is None:
            model = _ask({"request": "edit", "edits": []})["model"]
        return {"format": "gcs", "version": 1, "model": model}

    def load_document(self, args: Dict[str, Any]) -> Any:
        model = args["document"].get("model")
        answer = _ask({"request": "edit", "model": model, "edits": []})
        self.sketches[args["sketch"]] = answer["model"]
        return {"sketch": args["sketch"]}

    def list_sketches(self, args: Dict[str, Any]) -> Any:
        return {"sketches": sorted(self.sketches)}

    def _model(self, name: str) -> Optional[Dict[str, Any]]:
        if name not in self.sketches:
            raise ToolError(f"there is no sketch {name!r}: make it with new_sketch")
        return self.sketches[name]

    # ── The protocol ─────────────────────────────────────────────────────────

    def answer(self, message: Dict[str, Any]) -> Optional[Dict[str, Any]]:
        """The answer to one JSON-RPC message; none for a notification."""
        method = message.get("method")
        if "id" not in message:
            return None
        ident = message["id"]
        params = message.get("params") or {}
        try:
            result = self._handle(method, params)
        except RpcError as e:
            return {"jsonrpc": "2.0", "id": ident, "error": {"code": e.code, "message": str(e)}}
        return {"jsonrpc": "2.0", "id": ident, "result": result}

    def _handle(self, method: Any, params: Dict[str, Any]) -> Any:
        if method == "initialize":
            asked = params.get("protocolVersion")
            version = asked if asked in PROTOCOL_VERSIONS else PROTOCOL_VERSIONS[0]
            return {
                "protocolVersion": version,
                "capabilities": {"tools": {}},
                "serverInfo": {"name": "gcs", "version": "0.3.1"},
                "instructions": INSTRUCTIONS,
            }
        if method == "ping":
            return {}
        if method == "tools/list":
            tools = [
                {"name": name, "description": t["description"], "inputSchema": t["inputSchema"]}
                for name, t in self.tools.items()
            ]
            return {"tools": tools}
        if method == "tools/call":
            tool = self.tools.get(params.get("name"))
            if tool is None:
                raise RpcError(-32602, f"no tool {params.get('name')!r}")
            args = params.get("arguments") or {}
            missing = [k for k in tool["inputSchema"].get("required", []) if k not in args]
            if missing:
                raise RpcError(-32602, f"missing arguments: {', '.join(missing)}")
            call: Callable[[Dict[str, Any]], Any] = tool["call"]
            try:
                result = call(args)
            except ToolError as e:
                return _content(e.answer, error=True)
            return _content(result, error=False)
        raise RpcError(-32601, f"no method {method!r}")


class RpcError(Exception):
    """A JSON-RPC error: a call that is not one."""

    def __init__(self, code: int, message: str) -> None:
        super().__init__(message)
        self.code = code


class ToolError(Exception):
    """A tool call that could not be made: what the agent is told."""

    def __init__(self, message: str, answer: Optional[Dict[str, Any]] = None) -> None:
        super().__init__(message)
        self.answer = answer if answer is not None else {"error": message}


def _ask(asked: Dict[str, Any]) -> Dict[str, Any]:
    """The answer of `gcs.request` to `asked`; an error raised as one."""
    answer = json.loads(request(json.dumps({"format": "gcs", "version": 1, **asked})))
    if answer.get("answer") == "error":
        told = {"error": answer["message"]}
        if "at" in answer:
            told["at"] = answer["at"]
        raise ToolError(answer["message"], told)
    return answer


def _content(result: Any, error: bool) -> Dict[str, Any]:
    out: Dict[str, Any] = {
        "content": [{"type": "text", "text": json.dumps(result)}],
        "isError": error,
    }
    if isinstance(result, dict):
        out["structuredContent"] = result
    return out


def _name() -> Dict[str, Any]:
    return {"type": "string", "description": "The name of the sketch."}


def _object(properties: Dict[str, Any]) -> Dict[str, Any]:
    return {"type": "object", "properties": properties, "required": sorted(properties)}


def _list_of(item: Dict[str, Any], field: str) -> Dict[str, Any]:
    """The arguments of a tool that takes a sketch and a list of `item`: the
    definitions of the item's schema at the root, where its references go."""
    item = dict(item)
    defs = item.pop("$defs", {})
    item.pop("$schema", None)
    out = _object({"sketch": _name(), field: {"type": "array", "items": item}})
    if defs:
        out["$defs"] = defs
    return out


def _with_queries(edits: Dict[str, Any], query: Dict[str, Any]) -> Dict[str, Any]:
    """The arguments of `edit_sketch`: its edits, and the queries it may ask
    after them (not required), their definitions with the edits'."""
    query = dict(query)
    defs = dict(edits.get("$defs", {}))
    defs.update(query.pop("$defs", {}))
    query.pop("$schema", None)
    out = dict(edits)
    out["properties"] = dict(edits["properties"], queries={"type": "array", "items": query})
    if defs:
        out["$defs"] = defs
    return out


def _fields(schema: Dict[str, Any], defs: Dict[str, Any]) -> Any:
    """What a constraint kind's body is, in short: its fields and their types."""
    if "$ref" in schema:
        return schema["$ref"].rsplit("/", 1)[-1]
    if schema.get("type") == "object" and "properties" in schema:
        return {k: _fields(v, defs) for k, v in schema["properties"].items()}
    if "prefixItems" in schema:
        return [_fields(v, defs) for v in schema["prefixItems"]]
    if "items" in schema:
        return [_fields(schema["items"], defs)]
    kind = schema.get("type", "any")
    if kind == "integer":
        return "entity (a name or a number)"
    return kind


def serve(input: TextIO = sys.stdin, output: TextIO = sys.stdout) -> None:
    """Answers the messages of `input`, one a line, on `output`, until it ends."""
    server = Server()
    for line in input:
        line = line.strip()
        if not line:
            continue
        try:
            message = json.loads(line)
        except json.JSONDecodeError as e:
            reply: Optional[Dict[str, Any]] = {
                "jsonrpc": "2.0",
                "id": None,
                "error": {"code": -32700, "message": f"not JSON: {e}"},
            }
        else:
            reply = server.answer(message) if isinstance(message, dict) else None
        if reply is not None:
            output.write(json.dumps(reply) + "\n")
            output.flush()


def main(argv: Optional[List[str]] = None) -> None:
    serve()


if __name__ == "__main__":
    main()
