"""Local web server, and supervisor of the driver process.

Binds 127.0.0.1 only. Because this controls a motor, another web page in the same
browser must not be able to reach it: the Host and Origin headers are checked and
every API request needs the session token that only the served page knows.
"""
from __future__ import annotations

import dataclasses
import glob
import itertools
import json
import multiprocessing as mp
import pathlib
import secrets
import select
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from config_tool import profiles
from config_tool.motion import MODES, PARAMS, SNAPSHOT_NAME
from config_tool.registry import GROUPS
from config_tool.worker import COMMANDS, EXIT_NOT_IDLE, data_dir, run_rescue, run_worker

WEB_DIR = pathlib.Path(__file__).resolve().parent / "web"
STATIC = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/app.js": ("app.js", "text/javascript; charset=utf-8"),
    "/style.css": ("style.css", "text/css; charset=utf-8"),
}
MAX_BODY = 256 * 1024  # room for a profile import, JSON-escaped
REQUEST_TIMEOUT_S = 25.0
QUIT_TIMEOUT_S = 10.0
RESCUE_TIMEOUT_S = 25.0
CLEAN_EXIT_GRACE_S = 0.5
MAX_RESTARTS_PER_MINUTE = 3
NOT_IDLE = "COULD NOT CONFIRM IDLE: DISCONNECT THE BATTERY"


class RequestError(Exception):
    pass


class WorkerHandle:
    """Starts the driver process, talks to it, and rescues the driver if it dies."""

    def __init__(self, options: dict, log=print):
        self.options, self.log = options, log
        self._ctx = mp.get_context("spawn")
        self.estop_count = self._ctx.Value("L", 0)
        self.heartbeat = self._ctx.Value("d", time.monotonic())
        self._send_lock = threading.Lock()
        self._pending: dict[int, list] = {}
        self._ids = itertools.count(1)
        self._closing = threading.Event()
        self._restarts: list[float] = []
        self.state: dict = {}
        self.notice: str | None = None
        self.process = None
        self._start()
        self._monitor = threading.Thread(target=self._watch, name="worker-monitor", daemon=True)
        self._monitor.start()

    def _start(self) -> None:
        self.state = {}
        parent, child = self._ctx.Pipe()
        self.process = self._ctx.Process(target=run_worker, name="config-worker",
                                         args=(child, self.estop_count, self.heartbeat, self.options))
        self.process.start()
        child.close()
        self._conn = parent
        self._reader = threading.Thread(target=self._read, args=(parent,), daemon=True)
        self._reader.start()

    def _read(self, conn) -> None:
        while True:
            try:
                message = conn.recv()
            except (EOFError, OSError):
                return
            if message["type"] == "state":
                self.state = message["state"]
            else:
                waiter = self._pending.pop(message["id"], None)
                if waiter:
                    waiter[1] = message
                    waiter[0].set()

    def request(self, cmd: str, params: dict | None = None, timeout: float = REQUEST_TIMEOUT_S) -> dict:
        if not self.process.is_alive():
            raise RequestError("the driver process is not running")
        msg_id = next(self._ids)
        waiter = [threading.Event(), None]
        self._pending[msg_id] = waiter
        try:
            with self._send_lock:
                self._conn.send({"cmd": cmd, "id": msg_id, "params": params or {}})
        except (BrokenPipeError, OSError) as e:
            self._pending.pop(msg_id, None)
            raise RequestError("the driver process is not reachable") from e
        if not waiter[0].wait(timeout):
            self._pending.pop(msg_id, None)
            raise RequestError("the driver process did not answer")
        reply = waiter[1]
        if reply is None or not reply["ok"]:
            raise RequestError(reply["error"] if reply else "the driver process exited")
        return reply["result"]

    def press_estop(self) -> None:
        with self.estop_count.get_lock():
            self.estop_count.value += 1
        # The counter is what stops the motor; this only wakes the worker sooner.
        if self._send_lock.acquire(blocking=False):
            try:
                if select.select([], [self._conn], [], 0)[1]:
                    self._conn.send({"cmd": "wake"})
            except (BrokenPipeError, OSError, ValueError):
                pass
            finally:
                self._send_lock.release()

    def beat(self) -> None:
        self.heartbeat.value = time.monotonic()

    # -- supervision -------------------------------------------------------------
    def _may_be_energized(self) -> bool:
        return bool(self.state.get("connected") or self.state.get("busy")
                    or (data_dir(self.options) / SNAPSHOT_NAME).exists())

    def _needs_rescue(self, exit_code) -> bool:
        return exit_code == EXIT_NOT_IDLE or (exit_code != 0 and self._may_be_energized())

    def rescue(self) -> bool:
        options = {**self.options, "port": self.state.get("port") or self.options["port"]}
        process = self._ctx.Process(target=run_rescue, name="config-rescue", args=(options,))
        process.start()
        process.join(RESCUE_TIMEOUT_S)
        if process.is_alive():
            process.kill()
            process.join()
        return process.exitcode == 0

    def _after_exit(self) -> None:
        code = self.process.exitcode
        self._reader.join(1.0)  # take in the last state it managed to send
        if self._needs_rescue(code):
            self.log(f"driver process died (exit {code}); sending idle")
            ok = self.rescue()
            self.notice = ("The driver process died. Idle was sent to the driver." if ok
                           else f"The driver process died. {NOT_IDLE}")
        else:
            self.notice = f"The driver process exited (code {code})."
        self.log(self.notice)
        for waiter in list(self._pending.values()):
            waiter[0].set()
        self._pending.clear()

    def _watch(self) -> None:
        while not self._closing.is_set():
            self.process.join(0.2)
            if self.process.is_alive() or self._closing.is_set():
                continue
            # Ctrl+C reaches the worker too: its clean exit may be seen just before close() is called.
            if self.process.exitcode == 0 and self._closing.wait(CLEAN_EXIT_GRACE_S):
                continue
            self._after_exit()
            now = time.monotonic()
            self._restarts = [t for t in self._restarts if now - t < 60.0] + [now]
            if len(self._restarts) > MAX_RESTARTS_PER_MINUTE:
                self.notice = f"{self.notice} It keeps failing; restart the tool."
                self.state = {}
                return
            self._start()

    def close(self) -> None:
        """Idle, restore and close through the worker; rescue if that does not succeed."""
        if self._closing.is_set():
            return
        self._closing.set()
        self._monitor.join(RESCUE_TIMEOUT_S + 2)
        if self.process.is_alive():
            try:
                with self._send_lock:
                    self._conn.send({"cmd": "quit", "id": next(self._ids)})
            except (BrokenPipeError, OSError):
                pass
            self.process.join(QUIT_TIMEOUT_S)
            if self.process.is_alive():
                self.log("driver process did not stop; terminating it")
                self.process.kill()
                self.process.join()
        self._reader.join(1.0)
        if self._needs_rescue(self.process.exitcode):
            self.log("idle was sent" if self.rescue() else NOT_IDLE)


def _mode(key: str, mode) -> dict:
    """What does not depend on the preset; the ranges of the inputs come with the state."""
    params = [{"key": name, "label": PARAMS[name][0], "unit": PARAMS[name][1]} for name in mode.params]
    return {"key": key, "label": mode.label, "family": mode.family, "params": params}


def schema() -> dict:
    """What the page needs to draw the settings table and the motion modes."""
    return {"groups": [{"key": g.key, "label": g.label, "section": g.section,
                        "fields": [dataclasses.asdict(f) for f in g.fields]} for g in GROUPS],
            "modes": [_mode(key, mode) for key, mode in MODES.items()],
            "max_profile_bytes": profiles.MAX_BYTES}


class ConfigServer(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, port: int, worker: WorkerHandle, token: str | None = None):
        super().__init__(("127.0.0.1", port), Handler)
        self.worker = worker
        self.token = token or secrets.token_urlsafe(24)
        self.hosts = {f"127.0.0.1:{self.server_port}", f"localhost:{self.server_port}"}

    @property
    def url(self) -> str:
        return f"http://127.0.0.1:{self.server_port}/"


class Handler(BaseHTTPRequestHandler):
    server: ConfigServer
    timeout = 10

    def log_message(self, *_args) -> None:
        pass

    def _send(self, code: int, body: bytes, content_type: str) -> None:
        try:
            self.send_response(code)
            for key, value in (("Content-Type", content_type), ("Content-Length", str(len(body))),
                               ("Cache-Control", "no-store"), ("X-Content-Type-Options", "nosniff"),
                               ("X-Frame-Options", "DENY"), ("Referrer-Policy", "no-referrer"),
                               ("Content-Security-Policy",
                                "default-src 'self'; img-src 'self' data:; frame-ancestors 'none'")):
                self.send_header(key, value)
            self.end_headers()
            self.wfile.write(body)
        except ConnectionError:  # the page was closed or gave up waiting
            pass

    def _json(self, code: int, data: dict) -> None:
        # NaN is not valid JSON in the browser, and an uncalibrated driver reports it.
        self._send(code, json.dumps(_finite(data), allow_nan=False).encode(), "application/json")

    def _refused(self, need_token: bool) -> str | None:
        if self.headers.get("Host") not in self.server.hosts:
            return "bad Host header"
        origin = self.headers.get("Origin")
        if origin is not None and origin not in {f"http://{h}" for h in self.server.hosts}:
            return "cross-origin request"
        if need_token and not secrets.compare_digest(
                self.headers.get("X-Config-Token", "").encode("utf-8", "replace"), self.server.token.encode()):
            return "missing or wrong session token; reload the page"
        return None

    def do_GET(self) -> None:  # noqa: N802 - http.server naming
        path = self.path.split("?", 1)[0]
        api = path in ("/api/state", "/api/schema")
        refused = self._refused(need_token=api)
        if refused:
            return self._json(403, {"error": refused})
        if path == "/api/schema":
            return self._json(200, schema())
        if api:
            self.server.worker.beat()
            return self._json(200, {
                "state": self.server.worker.state,
                "server": {"notice": self.server.worker.notice,
                           "worker_alive": self.server.worker.process.is_alive(),
                           "ports": sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))},
            })
        if path not in STATIC:
            return self._json(404, {"error": "not found"})
        name, content_type = STATIC[path]
        body = (WEB_DIR / name).read_bytes()
        if name == "index.html":
            body = body.replace(b"__TOKEN__", self.server.token.encode())
        self._send(200, body, content_type)

    def do_POST(self) -> None:  # noqa: N802
        refused = self._refused(need_token=True)
        if refused:
            return self._json(403, {"error": refused})
        if self.headers.get("Content-Type", "").split(";")[0].strip() != "application/json":
            return self._json(415, {"error": "JSON only"})
        try:
            length = int(self.headers.get("Content-Length", ""))
        except ValueError:
            return self._json(411, {"error": "Content-Length required"})
        if not 0 <= length <= MAX_BODY:
            return self._json(413, {"error": "request too large"})
        try:
            params = json.loads(self.rfile.read(length) or b"{}")
            if not isinstance(params, dict):
                raise ValueError("not an object")
        except (ValueError, RecursionError):
            return self._json(400, {"error": "bad JSON"})
        cmd = self.path.removeprefix("/api/")
        if cmd in ("estop", "idle"):
            self.server.worker.press_estop()
            if not self.server.worker.process.is_alive():  # nobody is there to stop the motor
                return self._json(503, {"error": "the driver process is not running"})
            return self._json(200, {})
        if not self.path.startswith("/api/") or cmd not in COMMANDS:
            return self._json(404, {"error": "not found"})
        try:
            result = self.server.worker.request(cmd, params)
        except RequestError as e:
            return self._json(409, {"error": str(e)})
        self._json(200, result)


def _finite(value):
    if isinstance(value, float):
        return value if value == value and abs(value) != float("inf") else None
    if isinstance(value, dict):
        return {k: _finite(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_finite(v) for v in value]
    return value
