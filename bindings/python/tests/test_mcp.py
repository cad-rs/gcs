"""The MCP server (`python -m gcs.mcp`), run as a client runs it: a process
spoken to a JSON-RPC message a line, and over streamable HTTP (`--http`), a
message a POST; every tool's test runs over both."""

import json
import subprocess
import sys
import threading
import urllib.error
import urllib.request

import pytest

from gcs.mcp import HttpServer


class Client:
    def __init__(self) -> None:
        self.process = subprocess.Popen(
            [sys.executable, "-m", "gcs.mcp"],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
            encoding="utf-8",
        )
        self.next = 0

    def send(self, method, params=None, notify=False):
        message = {"jsonrpc": "2.0", "method": method}
        if params is not None:
            message["params"] = params
        if not notify:
            self.next += 1
            message["id"] = self.next
        self.process.stdin.write(json.dumps(message) + "\n")
        self.process.stdin.flush()
        if notify:
            return None
        reply = json.loads(self.process.stdout.readline())
        assert reply["id"] == self.next, reply
        return reply

    def call(self, tool, **arguments):
        reply = self.send("tools/call", {"name": tool, "arguments": arguments})
        result = reply["result"]
        return result["isError"], json.loads(result["content"][0]["text"])

    def close(self):
        self.process.stdin.close()
        assert self.process.wait(timeout=10) == 0


class HttpClient:
    """The same, over streamable HTTP: the server in this process, a
    session of its own."""

    def __init__(self) -> None:
        self.server = HttpServer(("127.0.0.1", 0))
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.session = None
        self.next = 0

    def send(self, method, params=None, notify=False):
        message = {"jsonrpc": "2.0", "method": method}
        if params is not None:
            message["params"] = params
        if not notify:
            self.next += 1
            message["id"] = self.next
        status, headers, reply = post(self.server, message, self.session)
        if method == "initialize":
            self.session = headers["Mcp-Session-Id"]
        if notify:
            assert (status, reply) == (202, None), reply
            return None
        assert status == 200 and reply["id"] == self.next, reply
        return reply

    def call(self, tool, **arguments):
        reply = self.send("tools/call", {"name": tool, "arguments": arguments})
        result = reply["result"]
        return result["isError"], json.loads(result["content"][0]["text"])

    def close(self):
        self.server.shutdown()
        self.server.server_close()


@pytest.fixture(params=["stdio", "http"])
def client(request):
    c = Client() if request.param == "stdio" else HttpClient()
    reply = c.send(
        "initialize",
        {"protocolVersion": "2025-06-18", "capabilities": {}, "clientInfo": {"name": "test", "version": "0"}},
    )
    assert reply["result"]["protocolVersion"] == "2025-06-18"
    assert "tools" in reply["result"]["capabilities"]
    c.send("notifications/initialized", notify=True)
    yield c
    c.close()


RECTANGLE = [
    {"edit": "add_line", "name": "bottom", "x1": 0, "y1": 0, "x2": 4.2, "y2": 0.1},
    {"edit": "add_line", "name": "right", "x1": 4.2, "y1": 0.1, "x2": 4.1, "y2": 3.1},
    {"edit": "add_line", "name": "top", "x1": 4.1, "y1": 3.1, "x2": -0.1, "y2": 2.9},
    {"edit": "add_line", "name": "left", "x1": -0.1, "y1": 2.9, "x2": 0, "y2": 0},
] + [
    {"edit": "constrain", "constraint": {"Coincident": [{"LineEnd": a}, {"LineStart": b}]}}
    for a, b in [("bottom", "right"), ("right", "top"), ("top", "left"), ("left", "bottom")]
] + [
    {"edit": "constrain", "constraint": {"Horizontal": "bottom"}},
    {"edit": "constrain", "constraint": {"Horizontal": "top"}},
    {"edit": "constrain", "constraint": {"Vertical": "left"}},
    {"edit": "constrain", "constraint": {"Vertical": "right"}},
    {"edit": "constrain", "name": "corner",
     "constraint": {"Fixed": {"point": {"LineStart": "bottom"}, "x": 0, "y": 0}}},
    {"edit": "constrain", "name": "width", "constraint": {"LineLength": {"line": "bottom", "length": 4}}},
    {"edit": "constrain", "name": "height", "constraint": {"LineLength": {"line": "left", "length": 3}}},
    {"edit": "solve"},
]


def test_its_tools_are_listed_with_their_schemas(client):
    tools = {t["name"]: t for t in client.send("tools/list")["result"]["tools"]}
    assert set(tools) == {
        "new_model", "edit_sketch", "query_sketch", "edit_space", "query_space",
        "edit_assembly", "query_assembly", "constraint_kinds",
        "get_document", "load_document", "list_models",
    }
    edit = tools["edit_sketch"]["inputSchema"]
    assert edit["required"] == ["edits", "model"]
    kinds = {b["properties"]["edit"]["const"] for b in edit["properties"]["edits"]["items"]["oneOf"]}
    assert {"add_line", "constrain", "solve", "remove_entity"} <= kinds
    # What the items refer to is at the root of the arguments' schema.
    for ref in json.dumps(edit["properties"]).split('"$ref": "')[1:]:
        assert ref.split('"')[0].split("/")[-1] in edit["$defs"]


def test_a_rectangle_is_built_and_asked_about_by_name(client):
    assert client.call("new_model", model="plate") == (False, {"model": "plate", "family": "sketch"})
    error, built = client.call("edit_sketch", model="plate", edits=RECTANGLE)
    assert not error, built
    assert built["results"][-1]["outcome"]["converged"]
    error, asked = client.call(
        "query_sketch", model="plate",
        queries=[{"query": "dof"}, {"query": "measure", "constraint": "width"}, {"query": "conflicts"}],
    )
    assert not error and asked["results"][0] == 0 and asked["results"][2] == []
    assert abs(asked["results"][1] - 4) < 1e-9
    # A conflicting dimension, then its conflict, by name.
    client.call("edit_sketch", model="plate", edits=[
        {"edit": "constrain", "name": "too wide", "constraint": {"LineLength": {"line": "top", "length": 5}}},
    ])
    _, asked = client.call("query_sketch", model="plate", queries=[{"query": "conflicts"}])
    (conflict,) = asked["results"][0]
    assert conflict["suggested"] == "too wide"
    assert client.call("list_models") == (False, {"models": [{"model": "plate", "family": "sketch"}]})


def test_what_cannot_be_made_makes_nothing(client):
    client.call("new_model", model="s")
    client.call("edit_sketch", model="s", edits=[{"edit": "add_point", "name": "p", "x": 0, "y": 0}])
    error, told = client.call("edit_sketch", model="s", edits=[
        {"edit": "add_point", "name": "q", "x": 1, "y": 0},
        {"edit": "constrain", "constraint": {"Horizontal": "nowhere"}},
    ])
    assert error and told["at"] == 1 and "nowhere" in told["error"]
    _, asked = client.call("query_sketch", model="s", queries=[{"query": "describe"}])
    assert [e["entity"] for e in asked["results"][0]["entities"]] == ["p"], "q was not added"
    error, told = client.call("query_sketch", model="elsewhere", queries=[])
    assert error and "no model" in told["error"]
    error, told = client.call("new_model", model="s")
    assert error


def test_a_document_goes_out_and_comes_back(client):
    client.call("new_model", model="a")
    client.call("edit_sketch", model="a", edits=RECTANGLE)
    error, document = client.call("get_document", model="a")
    assert not error and document["model"]["family"] == "sketch"
    assert client.call("load_document", model="b", document=document) == (False, {"model": "b", "family": "sketch"})
    _, asked = client.call("query_sketch", model="b", queries=[{"query": "measure", "constraint": "height"}])
    assert abs(asked["results"][0] - 3) < 1e-9


def test_the_constraint_kinds_are_listed(client):
    error, listed = client.call("constraint_kinds")
    assert not error
    kinds = {k["kind"]: k for k in listed["kinds"]}
    assert len(kinds) > 40
    assert kinds["LineLength"]["fields"] == {"line": "entity (a name or a number)", "length": "number"}
    assert kinds["Horizontal"]["what"]
    assert "LineStart" in {p["kind"] for p in listed["points"]}


def test_what_is_not_a_call_is_an_error(client):
    assert client.send("nowhere")["error"]["code"] == -32601
    reply = client.send("tools/call", {"name": "nothing", "arguments": {}})
    assert reply["error"]["code"] == -32602
    reply = client.send("tools/call", {"name": "edit_sketch", "arguments": {"model": "x"}})
    assert reply["error"]["code"] == -32602
    assert client.send("ping")["result"] == {}


def test_advice_is_edits_an_agent_makes_as_they_are(client):
    client.call("new_model", model="s")
    client.call("edit_sketch", model="s", edits=[
        {"edit": "add_point", "name": "p", "x": 0, "y": 0},
        {"edit": "add_point", "name": "q", "x": 3, "y": 4},
        {"edit": "fix", "entity": "p"},
        {"edit": "constrain", "name": "d5", "constraint": {"PointDistance": {"p1": {"Point": "p"}, "p2": {"Point": "q"}, "distance": 5}}},
        {"edit": "constrain", "name": "d6", "constraint": {"PointDistance": {"p1": {"Point": "p"}, "p2": {"Point": "q"}, "distance": 6}}},
    ])
    _, asked = client.call("query_sketch", model="s", queries=[{"query": "advise"}])
    conflict = asked["results"][0][0]
    assert conflict["problem"] == {"conflict": ["d6", "d5"]}
    first = conflict["fixes"][0]
    assert first == {"edit": "set_value", "constraint": "d6", "value": first["value"]}
    error, _ = client.call("edit_sketch", model="s", edits=[first, {"edit": "solve"}])
    assert not error
    _, asked = client.call("query_sketch", model="s", queries=[{"query": "conflicts"}])
    assert asked["results"][0] == []


def test_add_solve_and_diagnose_in_one_call(client):
    client.call("new_model", model="one")
    error, done = client.call(
        "edit_sketch", model="one", edits=RECTANGLE,
        queries=[{"query": "diagnose"}, {"query": "advise"}],
    )
    assert not error, done
    assert done["results"][-1]["outcome"]["converged"]
    diagnosis, advice = done["answers"]
    assert diagnosis["dof"] == 0 and diagnosis["conflicting"] == []
    assert advice == []


def test_a_rough_drawing_is_made_what_it_nearly_is(client):
    client.call("new_model", model="rough")
    error, done = client.call("edit_sketch", model="rough", edits=[
        {"edit": "add_line", "name": "bottom", "x1": 0, "y1": 0, "x2": 40, "y2": 0.1},
        {"edit": "add_line", "name": "right", "x1": 40.05, "y1": 0.1, "x2": 40.1, "y2": 30},
        {"edit": "add_line", "name": "top", "x1": 40.1, "y1": 30, "x2": 0.05, "y2": 29.9},
        {"edit": "add_line", "name": "left", "x1": 0.05, "y1": 29.92, "x2": 0, "y2": 0},
        {"edit": "infer"},
        {"edit": "solve"},
    ], queries=[{"query": "dof"}])
    assert not error, done
    assert len(done["results"][4]["added"]) == 8
    assert done["answers"] == [4]


def test_a_solve_takes_the_time_it_is_given(client):
    client.call("new_model", model="timed")
    error, done = client.call("edit_sketch", model="timed", edits=RECTANGLE[:-1] + [
        {"edit": "solve", "seconds": 0},
    ])
    assert not error, done
    assert done["results"][-1]["outcome"]["status"] == "Interrupted"
    # Not given one, it has the server's, and solves.
    error, done = client.call("edit_sketch", model="timed", edits=[{"edit": "solve"}])
    assert done["results"][0]["outcome"]["converged"]


POST = [
    {"edit": "add_plane", "name": "floor", "through": [0, 0, 0], "normal": [0, 0, 1]},
    {"edit": "fix", "entity": "floor"},
    {"edit": "add_point", "name": "spot", "at": [1, 2, 0]},
    {"edit": "fix", "entity": "spot"},
    {"edit": "add_line", "name": "post", "from": [1.1, 2.2, 0.3], "to": [1.5, 1.8, 4]},
    {"edit": "constrain", "name": "foot",
     "constraint": {"Coincident": [{"LineStart": "post"}, {"Point": "spot"}]}},
    {"edit": "constrain", "name": "upright",
     "constraint": {"LinePerpendicularPlane": {"line": "post", "plane": "floor"}}},
]


def test_a_space_sketch_with_a_workplane_is_built_by_name(client):
    assert client.call("new_model", model="frame", family="space") == (
        False, {"model": "frame", "family": "space"},
    )
    error, done = client.call("edit_space", model="frame", edits=POST + [
        {"edit": "add_workplane", "origin": [0, 0, 5], "normal": [0, 0, 1], "x_axis": [1, 0, 0]},
        {"edit": "workplane", "workplane": 0, "edits": [
            {"edit": "add_line", "name": "beam", "x1": 1.2, "y1": 1.9, "x2": 4, "y2": 2.3},
            {"edit": "constrain", "name": "level", "constraint": {"Horizontal": "beam"}},
            {"edit": "constrain", "name": "span", "constraint": {"LineLength": {"line": "beam", "length": 3}}},
        ]},
        {"edit": "constrain", "name": "joint", "constraint": {"Coincident": [
            {"LineEnd": "post"}, {"OnWorkplane": {"workplane": 0, "point": {"LineStart": "beam"}}},
        ]}},
        {"edit": "solve"},
    ], queries=[{"query": "diagnose"}, {"query": "describe"}])
    assert not error, done
    assert done["results"][-1]["outcome"]["converged"]
    diagnosis, described = done["answers"]
    assert diagnosis["dof"] == 0 and diagnosis["redundant"] == []
    (beam,) = described["workplanes"][0]["entities"]
    assert beam["entity"] == "beam"
    assert all(abs(a - b) < 1e-7 for a, b in zip(beam["params"], [1, 2, 4, 2]))
    # A model of one family is not edited with another's tools.
    error, told = client.call("edit_sketch", model="frame", edits=[])
    assert error and "edit_space" in told["error"]
    error, document = client.call("get_document", model="frame")
    assert not error and document["model"]["family"] == "space"
    assert client.call("load_document", model="copy", document=document) == (
        False, {"model": "copy", "family": "space"},
    )
    _, asked = client.call("query_space", model="copy", queries=[
        {"query": "measure", "constraint": {"workplane": 0, "constraint": "span"}},
    ])
    assert abs(asked["results"][0] - 3) < 1e-9


def test_an_assembly_is_built_and_driven_by_name(client):
    client.call("new_model", model="arm", family="assembly")
    frame = {"origin": [0, 0, 0], "rotation": [0, 0, 0, 1]}
    error, done = client.call("edit_assembly", model="arm", edits=[
        {"edit": "add_body", "name": "base"},
        {"edit": "add_body", "name": "arm", "position": [0.1, -0.2, 0.05], "rotation": [0.02, 0, 0.1, 1]},
        {"edit": "ground", "body": "base"},
        {"edit": "constrain", "name": "hinge", "constraint": {"Joint": {
            "body1": "base", "frame1": frame, "body2": "arm", "frame2": frame, "joint": "Revolute"}}},
        {"edit": "constrain", "name": "turn", "constraint": {"Drive": {
            "joint": "hinge", "coordinate": "Angle", "value": 0.5}}},
        {"edit": "solve"},
    ], queries=[{"query": "dof"}, {"query": "measure", "constraint": "turn"}])
    assert not error, done
    assert done["results"][-1]["outcome"]["converged"]
    assert done["answers"][0] == 0
    assert abs(done["answers"][1] - 0.5) < 1e-7
    assert client.call("list_models") == (False, {"models": [{"model": "arm", "family": "assembly"}]})


def test_the_constraint_kinds_of_each_family_are_listed(client):
    _, space = client.call("constraint_kinds", family="space")
    kinds = {k["kind"]: k for k in space["kinds"]}
    assert kinds["LineLength"]["fields"] == {"line": "entity (a name or a number)", "length": "number"}
    assert "OnWorkplane" in {p["kind"] for p in space["points"]}
    _, assembly = client.call("constraint_kinds", family="assembly")
    kinds = {k["kind"]: k for k in assembly["kinds"]}
    assert {"Joint", "Drive", "Mate", "Fixed"} <= set(kinds)
    assert kinds["Drive"]["fields"]["joint"] == "body or joint (a name or a number)"
    assert "Plane" in {f["kind"] for f in assembly["faces"]}
    assert "Concentric" in {r["kind"] for r in assembly["relations"]}
    error, told = client.call("constraint_kinds", family="nowhere")
    assert error


def test_a_call_out_of_time_is_told_so():
    # (In this process: the server's own time is too long to run out here.)
    from gcs.mcp import CALL_SECONDS, ToolError, _ask

    assert CALL_SECONDS > 0
    model = _ask({"request": "edit", "edits": RECTANGLE})["model"]
    with pytest.raises(ToolError) as told:
        _ask({"request": "query", "model": model, "queries": [{"query": "dof"}], "seconds": 0})
    answer = told.value.answer
    assert answer["interrupted"] and answer["at"] == 0 and answer["results"] == []
    assert "not done in 0 seconds" in answer["error"]
    assert _ask({"request": "query", "model": model, "queries": [{"query": "dof"}], "seconds": 60})[
        "results"
    ] == [0]


# ── Over streamable HTTP ─────────────────────────────────────────────────────

@pytest.fixture
def http():
    server = HttpServer(("127.0.0.1", 0))
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    yield server
    server.shutdown()
    server.server_close()


def post(server, message, session=None, accept="application/json, text/event-stream", **headers):
    """POSTs `message`: the status, the headers and the body read as JSON (or
    the data of its one event), none where there is none."""
    request = urllib.request.Request(server.url, data=json.dumps(message).encode(), method="POST")
    request.add_header("Content-Type", "application/json")
    request.add_header("Accept", accept)
    if session is not None:
        request.add_header("Mcp-Session-Id", session)
    for k, v in headers.items():
        request.add_header(k.replace("_", "-"), v)
    try:
        with urllib.request.urlopen(request, timeout=30) as reply:
            status, got, text = reply.status, dict(reply.headers), reply.read().decode()
    except urllib.error.HTTPError as e:
        status, got, text = e.code, dict(e.headers), e.read().decode()
    if got.get("Content-Type") == "text/event-stream":
        text = text.split("data: ", 1)[1].strip()
    return status, got, (json.loads(text) if text else None)


INITIALIZE = {
    "jsonrpc": "2.0", "id": 1, "method": "initialize",
    "params": {"protocolVersion": "2025-06-18", "capabilities": {}, "clientInfo": {"name": "test", "version": "0"}},
}


def test_over_http_a_client_has_a_session_of_its_own(http):
    status, headers, reply = post(http, INITIALIZE)
    assert status == 200 and reply["result"]["protocolVersion"] == "2025-06-18", reply
    session = headers["Mcp-Session-Id"]
    status, _, body = post(http, {"jsonrpc": "2.0", "method": "notifications/initialized"}, session)
    assert (status, body) == (202, None)
    status, _, reply = post(http, {"jsonrpc": "2.0", "id": 2, "method": "tools/list"}, session,
                            MCP_Protocol_Version="2025-06-18")
    assert status == 200 and any(t["name"] == "edit_sketch" for t in reply["result"]["tools"])

    def call(tool, session, **arguments):
        message = {"jsonrpc": "2.0", "id": 3, "method": "tools/call",
                   "params": {"name": tool, "arguments": arguments}}
        status, _, reply = post(http, message, session)
        assert status == 200, reply
        result = reply["result"]
        return result["isError"], json.loads(result["content"][0]["text"])

    assert call("new_model", session, model="r") == (False, {"model": "r", "family": "sketch"})
    error, built = call("edit_sketch", session, model="r", edits=RECTANGLE)
    assert not error, built
    error, asked = call("query_sketch", session, model="r", queries=[{"query": "dof"}])
    assert (error, asked["results"]) == (False, [0])

    # Another client's models are its own.
    _, headers, _ = post(http, INITIALIZE)
    other = headers["Mcp-Session-Id"]
    assert other != session
    assert call("list_models", other) == (False, {"models": []})
    assert call("list_models", session) == (False, {"models": [{"model": "r", "family": "sketch"}]})

    # A client that takes only an event stream is answered with one event.
    status, headers, reply = post(http, {"jsonrpc": "2.0", "id": 4, "method": "ping"}, session,
                                  accept="text/event-stream")
    assert (status, headers["Content-Type"], reply["result"]) == (200, "text/event-stream", {})

    # Ended, the session is no more.
    request = urllib.request.Request(http.url, method="DELETE")
    request.add_header("Mcp-Session-Id", session)
    with urllib.request.urlopen(request, timeout=30) as reply:
        assert reply.status == 200
    status, _, reply = post(http, {"jsonrpc": "2.0", "id": 5, "method": "ping"}, session)
    assert status == 404, reply


def test_over_http_what_is_no_call_is_refused(http):
    ping = {"jsonrpc": "2.0", "id": 1, "method": "ping"}
    assert post(http, ping)[0] == 400  # no session
    assert post(http, ping, "nowhere")[0] == 404
    assert post(http, INITIALIZE, Origin="https://example.com")[0] == 403
    assert post(http, INITIALIZE, Origin="http://localhost:3000")[0] == 200
    assert post(http, INITIALIZE, MCP_Protocol_Version="1999-01-01")[0] == 400
    request = urllib.request.Request(http.url, method="GET")
    with pytest.raises(urllib.error.HTTPError) as e:
        urllib.request.urlopen(request, timeout=30)
    assert e.value.code == 405
    request = urllib.request.Request(http.url.replace("/mcp", "/elsewhere"), data=b"{}", method="POST")
    with pytest.raises(urllib.error.HTTPError) as e:
        urllib.request.urlopen(request, timeout=30)
    assert e.value.code == 404
    request = urllib.request.Request(http.url, data=b"{not json", method="POST")
    with pytest.raises(urllib.error.HTTPError) as e:
        urllib.request.urlopen(request, timeout=30)
    assert e.value.code == 400


def test_the_command_serves_http_where_it_says():
    process = subprocess.Popen(
        [sys.executable, "-m", "gcs.mcp", "--http", "--port", "0"],
        stderr=subprocess.PIPE,
        text=True,
        encoding="utf-8",
    )
    try:
        said = process.stderr.readline()
        url = said.strip().rsplit(" ", 1)[1]
        assert url.startswith("http://127.0.0.1:") and url.endswith("/mcp"), said

        class At:
            pass

        at = At()
        at.url = url
        status, headers, reply = post(at, INITIALIZE)
        assert status == 200 and "Mcp-Session-Id" in headers, reply
    finally:
        process.terminate()
        process.wait(timeout=10)
