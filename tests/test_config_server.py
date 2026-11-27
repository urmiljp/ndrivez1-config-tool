"""Web server guards, and the real two-process setup with the fake driver."""
import contextlib
import http.client
import json
import os
import re
import signal
import threading
import time

import pytest

from config_tool.server import ConfigServer, WorkerHandle
from tests.fake_driver import connector_factory, write_passed_probes


class StubWorker:
    def __init__(self):
        self.state, self.notice, self.estops, self.beats, self.requests = {"connected": False}, None, 0, 0, []
        self.process = type("P", (), {"is_alive": lambda self: True})()

    def beat(self):
        self.beats += 1

    def press_estop(self):
        self.estops += 1

    def request(self, cmd, params):
        self.requests.append((cmd, params))
        return {}


@contextlib.contextmanager
def serving(worker):
    server = ConfigServer(0, worker)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        yield server
    finally:
        server.shutdown()
        server.server_close()


def call(server, method, path, body=None, headers=None, token=True):
    connection = http.client.HTTPConnection("127.0.0.1", server.server_port, timeout=30)
    base = {"X-Config-Token": server.token} if token else {}
    if method == "POST":
        base["Content-Type"] = "application/json"
    base.update(headers or {})
    payload = body if isinstance(body, (bytes, type(None))) else json.dumps(body).encode()
    if method == "POST" and payload is None:
        payload = b"{}"
    connection.request(method, path, payload, base)
    response = connection.getresponse()
    data = response.read()
    connection.close()
    return response, data


@pytest.fixture
def stub():
    worker = StubWorker()
    with serving(worker) as server:
        yield server, worker


def test_page_carries_the_token_and_refuses_framing(stub):
    server, _ = stub
    response, body = call(server, "GET", "/", token=False)
    assert response.status == 200 and re.search(rf'content="{server.token}"', body.decode())
    assert response.headers["X-Frame-Options"] == "DENY"
    assert "default-src 'self'" in response.headers["Content-Security-Policy"]
    assert server.server_address[0] == "127.0.0.1"


@pytest.mark.parametrize("headers, token", [
    ({"Host": "evil.example"}, True),
    ({"Origin": "http://evil.example"}, True),
    ({"Origin": "null"}, True),
    ({}, False),
    ({"X-Config-Token": "wrong"}, False),
])
@pytest.mark.parametrize("method, path", [("POST", "/api/confirm"), ("POST", "/api/estop"), ("GET", "/api/state")])
def test_foreign_requests_are_refused(stub, headers, token, method, path):
    server, worker = stub
    response, _ = call(server, method, path, headers=headers, token=token)
    assert response.status == 403
    assert worker.requests == [] and worker.estops == 0 and worker.beats == 0


@pytest.mark.parametrize("kwargs, status", [
    ({"headers": {"Content-Type": "text/plain"}}, 415),
    ({"body": b"[1]"}, 400),
    ({"body": b"{"}, 400),
    ({"body": b" " * (300 * 1024)}, 413),
])
def test_bad_bodies_are_refused(stub, kwargs, status):
    server, worker = stub
    try:
        response, _ = call(server, "POST", "/api/plan", **kwargs)
    except (ConnectionError, BrokenPipeError):
        assert status == 413  # refused before the body was read
    else:
        assert response.status == status
    assert worker.requests == []


def test_only_listed_commands_and_files_are_served(stub):
    server, worker = stub
    for path in ("/api/emergencyStop", "/api/run_pending", "/api/shutdown", "/plan"):
        assert call(server, "POST", path)[0].status == 404
    for path in ("/../server.py", "/server.py", "/api/profiles"):
        assert call(server, "GET", path)[0].status == 404
    assert worker.requests == []


def test_estop_idle_and_heartbeat(stub):
    server, worker = stub
    call(server, "POST", "/api/estop")
    call(server, "POST", "/api/idle")
    call(server, "GET", "/api/state")
    assert worker.estops == 2 and worker.beats == 1 and worker.requests == []


def test_estop_reports_failure_when_no_driver_process_is_running(stub):
    server, worker = stub
    worker.process = type("P", (), {"is_alive": lambda self: False})()
    response, body = call(server, "POST", "/api/estop")
    assert response.status == 503 and "not running" in json.loads(body)["error"] and worker.estops == 1


def test_non_finite_numbers_reach_the_browser_as_null(stub):
    server, worker = stub
    worker.state = {"x": float("nan"), "y": [float("inf"), 1.0]}
    assert json.loads(call(server, "GET", "/api/state")[1])["state"] == {"x": None, "y": [None, 1.0]}


def test_schema_describes_every_group(stub):
    data = json.loads(call(stub[0], "GET", "/api/schema")[1])
    assert {"motor", "startup"} <= {g["key"] for g in data["groups"]}
    # Ranges depend on the preset, so they come with the state and never with the schema.
    assert "limits" not in data and all("max" not in p for mode in data["modes"] for p in mode["params"])


# -- real processes -----------------------------------------------------------------
def wait_for(predicate, timeout=20.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        value = predicate()
        if value:
            return value
        time.sleep(0.05)
    raise AssertionError("timed out")


def logged(path):
    return [json.loads(line) for line in path.read_text().splitlines()] if path.exists() else []


def worker_options(tmp_path, log, **extra):
    """A worker on the fake driver that writes nothing outside tmp_path."""
    return {"connector_factory": connector_factory, "port": "/dev/ttyACM0", "profile_id": "ndrive_z1_5010_360kv",
            "fake_log": str(log), "data_dir": str(tmp_path / "data"), "user_dir": str(tmp_path / "user"),
            "behaviour_path": str(write_passed_probes(tmp_path)), **extra}


@pytest.fixture
def processes(tmp_path):
    log = tmp_path / "calls.jsonl"
    worker = WorkerHandle(worker_options(tmp_path, log), log=lambda *_: None)
    try:
        wait_for(lambda: worker.state.get("profiles"))
        yield worker, log
    finally:
        worker.close()


def test_closing_the_tool_idles_the_driver(processes):
    worker, log = processes
    worker.request("connect", {})
    pid = worker.process.pid
    worker.close()
    assert worker.process.exitcode == 0
    assert logged(log)[-1] == {"pid": pid, "call": "setDeviceToIdle", "args": []}


@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM])
def test_a_signal_to_the_worker_idles_before_it_exits(processes, sig):
    worker, log = processes
    worker.request("connect", {})
    pid = worker.process.pid
    os.kill(pid, sig)
    wait_for(lambda: worker.process.pid != pid and worker.process.is_alive())
    assert {"pid": pid, "call": "setDeviceToIdle", "args": []} in logged(log)


def test_killed_worker_is_rescued_and_replaced(processes):
    worker, log = processes
    worker.request("connect", {})
    pid = worker.process.pid
    assert logged(log) == []
    os.kill(pid, signal.SIGKILL)
    rescue = wait_for(lambda: [c for c in logged(log) if c["call"] == "setDeviceToIdle"])
    assert rescue[0]["pid"] not in (pid, os.getpid())
    wait_for(lambda: worker.process.pid != pid and worker.state.get("profiles"))
    assert "Idle was sent" in worker.notice and not worker.state["connected"]


def test_estop_over_http_reaches_the_driver(processes):
    worker, log = processes
    with serving(worker) as server:
        assert call(server, "POST", "/api/connect")[0].status == 200
        call(server, "POST", "/api/estop")
        wait_for(lambda: logged(log))
    assert logged(log)[0]["call"] == "setDeviceToIdle"


@pytest.mark.parametrize("code, connected, snapshot, expected", [
    (0, True, True, False), (3, False, False, True), (-9, True, False, True), (-9, False, True, True),
    (-9, False, False, False),
])
def test_when_a_dead_worker_needs_a_rescue(tmp_path, code, connected, snapshot, expected):
    handle = WorkerHandle.__new__(WorkerHandle)
    handle.options, handle.state = {"data_dir": str(tmp_path)}, {"connected": connected}
    if snapshot:
        (tmp_path / "motion_snapshot.json").write_text("{}")
    assert handle._needs_rescue(code) is expected


def operate(worker, action, word=""):
    plan = worker.request("plan", {"action": action})
    before = (worker.state.get("last_result") or {}).get("seq", 0)
    worker.request("confirm", {"plan_id": plan["plan_id"], "typed": word})

    def done():
        worker.beat()  # what an open browser tab does
        result = worker.state.get("last_result")
        return result if result and result["seq"] > before and not worker.state.get("busy") else None

    result = wait_for(done)
    assert result["ok"], result


@pytest.fixture
def active(tmp_path):
    log = tmp_path / "calls.jsonl"
    worker = WorkerHandle(worker_options(tmp_path, log, fake_calibrated=True), log=lambda *_: None)
    try:
        wait_for(lambda: worker.state.get("profiles"))
        worker.request("connect", {})
        worker.beat()
        operate(worker, "activate", "GO")
        yield worker, log, tmp_path / "data" / "motion_snapshot.json"
    finally:
        worker.close()


def after_activation(log):
    calls = [c["call"] for c in logged(log)]
    return calls[calls.index("setDeviceToActive") + 1:]


def test_a_silent_browser_stops_the_motor(active):
    worker, log, snapshot = active
    stopped = wait_for(lambda: worker.state.get("motion", {}).get("stopped"), timeout=8.0)
    assert "browser" in stopped
    assert after_activation(log)[0] == "setDeviceToIdle" and not snapshot.exists()


def test_closing_the_tool_while_active_idles_and_restores(active):
    worker, log, snapshot = active
    worker.beat()
    worker.close()
    assert after_activation(log)[:4] == ["setDeviceToIdle", "setMotorParameters", "setPositionControllerGain",
                                         "setVelocityControllerGains"]
    assert worker.process.exitcode == 0 and not snapshot.exists()


def test_killing_the_worker_while_active_rescues_and_restores(active):
    worker, log, snapshot = active
    pid = worker.process.pid
    worker.beat()
    assert snapshot.exists()
    os.kill(pid, signal.SIGKILL)
    wait_for(lambda: not snapshot.exists())
    rescue = [c for c in logged(log) if c["pid"] != pid]
    assert [c["call"] for c in rescue][:2] == ["setDeviceToIdle", "setMotorParameters"]
