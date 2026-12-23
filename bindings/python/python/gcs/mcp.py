"""An MCP server of the solver: an agent builds, solves and asks about 2D
sketches, 3D sketches and assemblies through it, calling everything by name.

    python -m gcs.mcp                           # standard input and output
    python -m gcs.mcp --http --port 8000        # http://127.0.0.1:8000/mcp

It speaks the Model Context Protocol over standard input and output (JSON-RPC
2.0, a message a line), or over HTTP as the protocol's streamable HTTP has it
(one endpoint, ``/mcp``: a message POSTed, a request answered with JSON, or
as an event stream to a client that takes only that; a notification with 202;
a session for each client that initializes, its ``Mcp-Session-Id`` on every
call after, ended by DELETE; no stream of the server's own, so GET is 405). It
listens on 127.0.0.1 unless told otherwise, and refuses a call from a page
of another origin. It needs nothing but this package and Python's own
library. It holds models by name, a client's for as long as its session lasts
(over standard input and output, the one client's for as long as it runs),
each of a family: a 2D sketch (``sketch``), a 3D sketch with the 2D sketches
on its workplanes (``space``), or an assembly of rigid bodies (``assembly``).
Its tools:

- ``new_model``: an empty model of a name and a family.
- ``edit_sketch``, ``edit_space``, ``edit_assembly``: a list of edits of a
  model of that family (add, constrain, remove, set a value, name, solve,
  ...), made whole or not at all.
- ``query_sketch``, ``query_space``, ``query_assembly``: a list of questions
  (describe, diagnose, conflicts, freedoms, would_add, measure,
  sensitivities, evaluate, variants, ...).
- ``constraint_kinds``: every kind of constraint of a family, with its
  fields.
- ``get_document`` and ``load_document``: a model as a document of the
  interchange format, out and in.
- ``list_models``.

The edits and queries are those of ``gcs.request`` (see ``gcs_host::agent``):
an entity, a body or a constraint is called by its name or its number, in a
constraint a text is the name of what it stands for, and the answers call by
name what has one.
"""

import argparse
import json
import sys
import threading
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Callable, Dict, List, Optional, TextIO, Tuple
from urllib.parse import urlsplit

from ._gcs import agent_schema, request, schema

#: How long a solve that is given no time takes at most, in seconds.
SOLVE_SECONDS = 30.0

#: How long the edits of one call, or its queries, take at most, in seconds:
#: past it the call is answered as interrupted, and nothing is made.
CALL_SECONDS = 60.0

#: The versions of the protocol this speaks, the newest first.
PROTOCOL_VERSIONS = ["2025-06-18", "2025-03-26", "2024-11-05"]

#: The families of models, and what each is.
FAMILIES = {
    "sketch": "a 2D sketch",
    "space": "a 3D sketch, with the 2D sketches on its workplanes",
    "assembly": "an assembly of rigid bodies",
}

#: The definition, in the schema of a document, of the constraints of each
#: family, and of what else a constraint of it takes, listed with the kinds.
CONSTRAINTS = {
    "sketch": ("Constraint", {"points": "PointRef"}),
    "space": ("SpaceConstraint", {"points": "SpacePointRef"}),
    "assembly": ("ConstraintKind", {"faces": "Face", "relations": "Relation"}),
}

INSTRUCTIONS = """\
A geometric constraint solver for 2D sketches, 3D sketches and assemblies. Make
a model (new_model, with its family: "sketch", "space" or "assembly"), add
geometry and constraints to it by name (edit_sketch, edit_space or
edit_assembly: add_point, add_line, add_body, constrain, ...; give everything a
name and call it by its name), solve it (the edit "solve"), and ask about it
(query_sketch, query_space, query_assembly: describe, diagnose, conflicts,
freedoms). A model is fully defined when "dof" is 0. When something is wrong
(a solve does not converge, a constraint is redundant, the model can still
move), ask "advise": each problem with its cause and its fixes, each fix an
edit to pass to the edit tool of the model's family as it is. Geometry of a
sketch, 2D or 3D, drawn roughly (corners nearly joined, lines nearly level or
along an axis) is made what it nearly is by the edit "infer"; the query
"infer" shows first what it would add. The query "evaluate" says whether a model
solves and is fully defined (and how like a reference sketch it is), and
"variants" solves a batch of dimension values on copies. A 3D sketch holds 2D
sketches on its workplanes (the edit "add_workplane", then the edit "workplane"
with 2D edits; "free_workplane" lets one move); a 3D constraint takes a point of
one as {"OnWorkplane": {"workplane": 0, "point": {"LineEnd": "name"}}}. An
assembly's bodies are rigid: "ground" holds one, joints and mates relate two, a
drive turns or slides a joint, "scale" puts one in larger or smaller.
constraint_kinds lists every constraint of a family."""


class Server:
    """The models, and the answers to the calls of an MCP client."""

    def __init__(self) -> None:
        #: Each model's family and model, by name (the model none: empty,
        #: never edited).
        self.models: Dict[str, Dict[str, Any]] = {}
        agent = json.loads(agent_schema())
        self.tools: Dict[str, Dict[str, Any]] = {
            "new_model": {
                "description": (
                    "Make an empty model of the name `model`: of the family "
                    "`family`, a 2D sketch (\"sketch\", the default), a 3D "
                    "sketch (\"space\") or an assembly (\"assembly\")."
                ),
                "inputSchema": {
                    "type": "object",
                    "properties": {"model": _name(), "family": _family()},
                    "required": ["model"],
                },
                "call": self.new_model,
            },
        }
        for family, what in FAMILIES.items():
            self.tools[f"edit_{family}"] = {
                "description": (
                    f"Make a list of edits to {what}, in order: whole, or (if "
                    "one cannot be made) not at all, the answer saying which "
                    "edit (`at`) and why. Each edit's answer is in `results`: "
                    "what was added and what it is called, what a solve came "
                    "to. Give what you add a `name`, and call it by that name. "
                    "With `queries`, they are asked of the model as the edits "
                    "leave it, and answered in `answers`: add, solve and "
                    "diagnose in one call."
                ),
                "inputSchema": _with_queries(
                    _list_of(agent[family]["edit"], "edits"), agent[family]["query"]
                ),
                "call": self._editor(family),
            }
            self.tools[f"query_{family}"] = {
                "description": (
                    f"Ask a list of questions about {what}; the answers, in "
                    "order, in `results`, everything called by its name."
                ),
                "inputSchema": _list_of(agent[family]["query"], "queries"),
                "call": self._asker(family),
            }
        self.tools.update(
            {
                "constraint_kinds": {
                    "description": (
                        "Every kind of constraint of a family (\"sketch\" if "
                        "none), with its fields and what it asks for, as "
                        "`constrain` takes it; and what a constraint of it "
                        "takes: the kinds of point (of a sketch), of face and "
                        "of relation (of an assembly)."
                    ),
                    "inputSchema": {
                        "type": "object",
                        "properties": {"family": _family()},
                        "required": [],
                    },
                    "call": self.constraint_kinds,
                },
                "get_document": {
                    "description": "A model as a document of the interchange format.",
                    "inputSchema": _object({"model": _name()}),
                    "call": self.get_document,
                },
                "load_document": {
                    "description": (
                        "Hold the model of a document of the interchange "
                        "format (of any family) as the model of the name `model`."
                    ),
                    "inputSchema": _object({"model": _name(), "document": {"type": "object"}}),
                    "call": self.load_document,
                },
                "list_models": {
                    "description": "The models held: the name and the family of each.",
                    "inputSchema": _object({}),
                    "call": self.list_models,
                },
            }
        )

    # ── The tools ────────────────────────────────────────────────────────────

    def new_model(self, args: Dict[str, Any]) -> Any:
        name = args["model"]
        family = args.get("family", "sketch")
        if family not in FAMILIES:
            raise ToolError(f"no family {family!r}: one of {', '.join(FAMILIES)}")
        if name in self.models:
            raise ToolError(f"there is a model {name!r} already")
        self.models[name] = {"family": family, "model": None}
        return {"model": name, "family": family}

    def _editor(self, family: str) -> Callable[[Dict[str, Any]], Any]:
        def edit(args: Dict[str, Any]) -> Any:
            name = args["model"]
            held = self._held(name, family)
            # A solve that is given no time takes at most SOLVE_SECONDS: an
            # agent waits for this server, and a model that does not solve is
            # to say so.
            edits = [
                dict(e, seconds=SOLVE_SECONDS)
                if isinstance(e, dict) and e.get("edit") == "solve" and "seconds" not in e
                else e
                for e in args["edits"]
            ]
            asked: Dict[str, Any] = {
                "request": "edit",
                "family": family,
                "edits": edits,
                "seconds": CALL_SECONDS,
            }
            if held["model"] is not None:
                asked["model"] = held["model"]
            answer = _ask(asked)
            held["model"] = answer["model"]
            out = {"results": answer["results"]}
            if args.get("queries"):
                queried = _ask(
                    {
                        "request": "query",
                        "model": answer["model"],
                        "queries": args["queries"],
                        "seconds": CALL_SECONDS,
                    }
                )
                out["answers"] = queried["results"]
            return out

        return edit

    def _asker(self, family: str) -> Callable[[Dict[str, Any]], Any]:
        def query(args: Dict[str, Any]) -> Any:
            model = self._model(self._held(args["model"], family))
            answer = _ask(
                {
                    "request": "query",
                    "model": model,
                    "queries": args["queries"],
                    "seconds": CALL_SECONDS,
                }
            )
            return {"results": answer["results"]}

        return query

    def constraint_kinds(self, args: Dict[str, Any]) -> Any:
        family = args.get("family", "sketch")
        if family not in CONSTRAINTS:
            raise ToolError(f"no family {family!r}: one of {', '.join(FAMILIES)}")
        document = json.loads(schema("document"))
        defs = document["$defs"]
        constraints, takes = CONSTRAINTS[family]
        kinds = []
        for kind in defs[constraints]["oneOf"]:
            (name,) = kind["required"]
            kinds.append(
                {
                    "kind": name,
                    "what": kind.get("description", ""),
                    "fields": _fields(kind["properties"][name], defs, family),
                }
            )
        out: Dict[str, Any] = {"family": family, "kinds": kinds}
        for field, definition in takes.items():
            out[field] = [k for v in defs[definition]["oneOf"] for k in _variants(v, defs, family)]
        return out

    def get_document(self, args: Dict[str, Any]) -> Any:
        held = self._held(args["model"], None)
        return {"format": "gcs", "version": 1, "model": self._model(held)}

    def load_document(self, args: Dict[str, Any]) -> Any:
        model = args["document"].get("model")
        family = model.get("family") if isinstance(model, dict) else None
        if family not in FAMILIES:
            raise ToolError(f"a document of the family {family!r}: one of {', '.join(FAMILIES)}")
        answer = _ask({"request": "edit", "model": model, "edits": []})
        self.models[args["model"]] = {"family": family, "model": answer["model"]}
        return {"model": args["model"], "family": family}

    def list_models(self, args: Dict[str, Any]) -> Any:
        return {
            "models": [
                {"model": name, "family": held["family"]}
                for name, held in sorted(self.models.items())
            ]
        }

    def _held(self, name: str, family: Optional[str]) -> Dict[str, Any]:
        """The model of the name `name`, of the family `family` if given."""
        if name not in self.models:
            raise ToolError(f"there is no model {name!r}: make it with new_model")
        held = self.models[name]
        if family is not None and held["family"] != family:
            other = held["family"]
            raise ToolError(
                f"{name!r} is a model of the {other} family: edit_{other} and "
                f"query_{other} are its tools"
            )
        return held

    def _model(self, held: Dict[str, Any]) -> Dict[str, Any]:
        """The model `held` holds; an empty one of its family if none yet."""
        if held["model"] is None:
            return _ask({"request": "edit", "family": held["family"], "edits": []})["model"]
        return held["model"]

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
                "serverInfo": {"name": "gcs", "version": "0.8.0"},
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
    if answer.get("answer") in ("error", "interrupted"):
        told: Dict[str, Any] = {"error": answer["message"]}
        if answer["answer"] == "interrupted":
            # Out of time: what was answered before it, and nothing made.
            told["interrupted"] = True
            if "results" in answer:
                told["results"] = answer["results"]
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
    return {"type": "string", "description": "The name of the model."}


def _family() -> Dict[str, Any]:
    return {
        "type": "string",
        "enum": list(FAMILIES),
        "description": "; ".join(f"{k}: {v}" for k, v in FAMILIES.items()),
    }


def _object(properties: Dict[str, Any]) -> Dict[str, Any]:
    return {"type": "object", "properties": properties, "required": sorted(properties)}


def _list_of(item: Dict[str, Any], field: str) -> Dict[str, Any]:
    """The arguments of a tool that takes a model and a list of `item`: the
    definitions of the item's schema at the root, where its references go."""
    item = dict(item)
    defs = item.pop("$defs", {})
    item.pop("$schema", None)
    out = _object({"model": _name(), field: {"type": "array", "items": item}})
    if defs:
        out["$defs"] = defs
    return out


def _with_queries(edits: Dict[str, Any], query: Dict[str, Any]) -> Dict[str, Any]:
    """The arguments of an edit tool: its edits, and the queries it may ask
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


#: What a number in a constraint of each family is, where it is a reference.
REFERENCE = {
    "sketch": "entity (a name or a number)",
    "space": "entity (a name or a number)",
    "assembly": "body or joint (a name or a number)",
}


def _fields(schema: Dict[str, Any], defs: Dict[str, Any], family: str) -> Any:
    """What a constraint kind's body is, in short: its fields and their types."""
    if "$ref" in schema:
        return schema["$ref"].rsplit("/", 1)[-1]
    if schema.get("type") == "object" and "properties" in schema:
        return {k: _fields(v, defs, family) for k, v in schema["properties"].items()}
    if "prefixItems" in schema:
        return [_fields(v, defs, family) for v in schema["prefixItems"]]
    if "items" in schema:
        return [_fields(schema["items"], defs, family)]
    kind = schema.get("type", "any")
    if kind == "integer":
        return REFERENCE[family]
    return kind


def _variants(variant: Dict[str, Any], defs: Dict[str, Any], family: str) -> List[Dict[str, Any]]:
    """The kinds of a point, a face or a relation one entry of its schema is
    (several, for kinds that have no fields): the name, what it is, and the
    fields of each."""
    what = variant.get("description", "")
    if "const" in variant:
        return [{"kind": variant["const"], "what": what}]
    if "enum" in variant:
        return [{"kind": name, "what": what} for name in variant["enum"]]
    (name,) = variant["required"]
    fields = _fields(variant["properties"][name], defs, family)
    return [{"kind": name, "what": what, "fields": fields}]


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


#: The hosts a page may be served from to call the server over HTTP: this
#: machine's.
LOCAL_HOSTS = {"localhost", "127.0.0.1", "::1", "[::1]"}


class _Session:
    """A client's server and models over HTTP, one call at a time."""

    def __init__(self) -> None:
        self.server = Server()
        self.lock = threading.Lock()


class HttpServer(ThreadingHTTPServer):
    """The MCP server over streamable HTTP (see the module docs): its
    sessions, by their ids."""

    daemon_threads = True

    def __init__(self, address: Tuple[str, int], path: str = "/mcp") -> None:
        super().__init__(address, _Handler)
        self.path = path
        self.sessions: Dict[str, _Session] = {}
        self.sessions_lock = threading.Lock()

    @property
    def url(self) -> str:
        """Where it listens: ``http://host:port/mcp``."""
        host, port = self.server_address[:2]
        return f"http://{host}:{port}{self.path}"


class _Handler(BaseHTTPRequestHandler):
    server: HttpServer
    protocol_version = "HTTP/1.1"

    def log_message(self, format: str, *args: Any) -> None:
        # Nothing on standard error for each call.
        pass

    def _reply(self, status: int, body: Optional[Any] = None,
               headers: Optional[Dict[str, str]] = None, stream: bool = False) -> None:
        data = b""
        if body is not None and stream:
            data = ("event: message\ndata: " + json.dumps(body) + "\n\n").encode()
        elif body is not None:
            data = json.dumps(body).encode()
        self.send_response(status)
        if body is not None:
            kind = "text/event-stream" if stream else "application/json"
            self.send_header("Content-Type", kind)
        for k, v in (headers or {}).items():
            self.send_header(k, v)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _error(self, status: int, code: int, message: str) -> None:
        error = {"jsonrpc": "2.0", "id": None, "error": {"code": code, "message": message}}
        self._reply(status, error)

    def _checked(self) -> bool:
        """That the call is to the endpoint, from no page of another origin;
        else answered."""
        if urlsplit(self.path).path != self.server.path:
            self._reply(404)
            return False
        origin = self.headers.get("Origin")
        if origin is not None and urlsplit(origin).hostname not in LOCAL_HOSTS:
            self._error(403, -32000, f"a call from the origin {origin!r}, not this machine's")
            return False
        version = self.headers.get("MCP-Protocol-Version")
        if version is not None and version not in PROTOCOL_VERSIONS:
            self._error(400, -32000, f"protocol version {version!r}: this speaks {PROTOCOL_VERSIONS}")
            return False
        return True

    def _session(self) -> Optional[_Session]:
        """The session the call names; answered, and none, where it names
        none or one that is not."""
        name = self.headers.get("Mcp-Session-Id")
        if name is None:
            self._error(400, -32000, "no Mcp-Session-Id: initialize first")
            return None
        with self.server.sessions_lock:
            session = self.server.sessions.get(name)
        if session is None:
            self._error(404, -32001, f"no session {name!r}: initialize again")
        return session

    def do_GET(self) -> None:
        if self._checked():
            # No stream of the server's own to listen to.
            self._reply(405, headers={"Allow": "POST, DELETE"})

    def do_DELETE(self) -> None:
        if not self._checked():
            return
        name = self.headers.get("Mcp-Session-Id")
        with self.server.sessions_lock:
            gone = name is not None and self.server.sessions.pop(name, None) is not None
        self._reply(200 if gone else 404)

    def do_POST(self) -> None:
        # The body first, whatever the answer: a connection closed with what
        # the client sent unread ends in a reset on some systems (Windows),
        # and the answer to a call refused is lost with it.
        length = int(self.headers.get("Content-Length") or 0)
        body = self.rfile.read(length)
        if not self._checked():
            return
        try:
            message = json.loads(body or b"null")
        except (json.JSONDecodeError, UnicodeDecodeError) as e:
            self._error(400, -32700, f"not JSON: {e}")
            return
        messages = message if isinstance(message, list) else [message]
        if not messages or not all(isinstance(m, dict) for m in messages):
            self._error(400, -32600, "a message is a JSON-RPC object")
            return
        accept = self.headers.get("Accept", "")
        stream = "text/event-stream" in accept and "application/json" not in accept
        headers: Dict[str, str] = {}
        if any(m.get("method") == "initialize" for m in messages):
            # A session of its own for each client that begins.
            name = uuid.uuid4().hex
            session = _Session()
            with self.server.sessions_lock:
                self.server.sessions[name] = session
            headers["Mcp-Session-Id"] = name
        else:
            found = self._session()
            if found is None:
                return
            session = found
        with session.lock:
            replies = [r for r in map(session.server.answer, messages) if r is not None]
        if not replies:
            # Notifications and responses only.
            self._reply(202, headers=headers)
            return
        body = replies if isinstance(message, list) else replies[0]
        self._reply(200, body, headers, stream)


def serve_http(host: str = "127.0.0.1", port: int = 8000, path: str = "/mcp") -> None:
    """Answers MCP clients over streamable HTTP at ``http://host:port/path``
    until interrupted."""
    server = HttpServer((host, port), path)
    print(f"gcs MCP server at {server.url}", file=sys.stderr, flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


def main(argv: Optional[List[str]] = None) -> None:
    parser = argparse.ArgumentParser(
        prog="gcs-mcp",
        description="The MCP server of the gcs solver: over standard input and output, or HTTP.",
    )
    parser.add_argument("--http", action="store_true", help="speak streamable HTTP")
    parser.add_argument("--host", default="127.0.0.1", help="where to listen (127.0.0.1)")
    parser.add_argument("--port", type=int, default=8000, help="the port (8000)")
    parser.add_argument("--path", default="/mcp", help="the endpoint (/mcp)")
    args = parser.parse_args(argv)
    if args.http:
        serve_http(args.host, args.port, args.path)
    else:
        serve()


if __name__ == "__main__":
    main()
