"""Processes that touch the driver. Only code run here ever loads the vendor SDK.

run_worker  owns the driver for the life of the tool: polling, operations, cleanup.
run_rescue  one-shot, started by the server if the worker dies: idle, restore, close.

The worker exits 0 only after it has confirmed idle (or was never connected).
"""
from __future__ import annotations

import multiprocessing as mp
import pathlib
import select
import signal
import sys
import time

from config_tool.driver.connection import open_driver
from config_tool.motion import SNAPSHOT_NAME, restore_snapshot
from config_tool.service import IDLE_ATTEMPTS, DriverService, UserError
from config_tool.driver.setup_driver import GuardedDriver

PUBLISH_PERIOD_S = 0.1
EXIT_NOT_IDLE = 3
ROOT = pathlib.Path(__file__).resolve().parents[1]

COMMANDS = {
    "connect": lambda s, p: s.connect(p.get("port"), p.get("node")),
    "disconnect": lambda s, p: s.disconnect(),
    "select_profile": lambda s, p: s.select_profile(p.get("profile_id")),
    "import_profile": lambda s, p: s.import_profile(p.get("text")),
    "export_profile": lambda s, p: s.export_profile(p.get("profile_id")),
    "export_driver": lambda s, p: s.export_driver(p.get("name")),
    "plan": lambda s, p: s.plan(p.get("action"), p.get("params")),
    "confirm": lambda s, p: s.confirm(p.get("plan_id"), p.get("typed", "")),
    "clear_errors": lambda s, p: s.clear_errors(),
    "reset_turns": lambda s, p: s.reset_turns(),
    "motion": lambda s, p: s.motion_command(p.get("mode"), p.get("params")),
}


class SdkConnector:
    """The real driver over the NLink, through the vendor SDK."""

    def __init__(self, log=print):
        self.log = log

    @property
    def sdk_version(self) -> str:
        try:
            import nmotion_transport as nt
        except ImportError:
            return "(not installed)"
        return nt.getCurrentLibraryVersion()

    def __call__(self, port: str, node: int | None):
        return open_driver("usb", port, node, log=self.log)


def make_connector(options: dict, log=print):
    factory = options.get("connector_factory")  # tests only: no command-line option sets it
    return factory(options, log) if factory else SdkConnector(log)


def data_dir(options: dict) -> pathlib.Path:
    if options.get("data_dir"):
        return pathlib.Path(options["data_dir"])
    return ROOT / "logs" / "config_tool"


def run_worker(conn, estop, heartbeat, options: dict) -> None:
    stopping = False

    def on_signal(_signum, _frame):
        nonlocal stopping
        stopping = True

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, on_signal)
    parent = mp.parent_process()
    last_publish = 0.0
    service: DriverService | None = None

    def stop_requested() -> bool:
        return stopping or (parent is not None and not parent.is_alive())

    def send(message: dict) -> None:
        nonlocal stopping
        try:
            conn.send(message)
        except (BrokenPipeError, OSError):
            stopping = True

    def publish(force: bool = False) -> None:
        nonlocal last_publish
        if service is None or (not force and time.monotonic() - last_publish < PUBLISH_PERIOD_S):
            return
        # Never block on a stalled server: the watchdog must keep running.
        if not select.select([], [conn], [], 0)[1]:
            return
        last_publish = time.monotonic()
        send({"type": "state", "state": service.state()})

    def handle(message: dict, busy: bool = False) -> None:
        nonlocal stopping
        cmd, msg_id = message.get("cmd"), message.get("id")
        if cmd == "wake":  # E-STOP pressed: act without waiting for the next poll
            if not busy:
                service.check_estop()
            return
        reply = {"type": "reply", "id": msg_id, "ok": True, "result": {}}
        try:
            if cmd == "quit":
                stopping = True
            elif busy:
                raise UserError(f"busy: {service.busy}")
            elif cmd not in COMMANDS:
                raise UserError("unknown command")
            else:
                reply["result"] = COMMANDS[cmd](service, message.get("params") or {})
        except UserError as e:
            reply.update(ok=False, error=str(e))
        except Exception as e:  # noqa: BLE001 - report, and make sure nothing keeps running
            service.log(f"{cmd} failed: {e!r}")
            service.idle(f"{cmd} failed")
            reply.update(ok=False, error=f"{type(e).__name__}: {e}")
        publish(force=True)  # so the reply never arrives before the state it caused
        send(reply)

    def pump() -> None:
        """Keep answering the server while a long operation is running."""
        nonlocal stopping
        try:
            while conn.poll(0):
                handle(conn.recv(), busy=True)
        except (EOFError, OSError):
            stopping = True

    ok = False
    try:
        service = DriverService(
            make_connector(options, log=lambda m: service.log(m) if service else print(m)),
            port=options["port"], profile_id=options["profile_id"], data_dir=data_dir(options),
            estop_count=lambda: estop.value, heartbeat_age=lambda: time.monotonic() - heartbeat.value,
            pump=pump, publish=publish, stop_requested=stop_requested,
            **{k: options[k] for k in ("user_dir", "behaviour_path") if options.get(k)})
        publish(force=True)
        period = service.limits.period_s
        due = time.monotonic()
        while not stop_requested():
            try:
                # Always look for a request between polls, even if polling takes longer than the period.
                if conn.poll(max(0.0, due - time.monotonic())):
                    handle(conn.recv())
                    service.run_pending()
            except (EOFError, OSError):
                break
            if time.monotonic() >= due:
                started = time.monotonic()
                service.tick()
                publish()
                due = max(started + period, time.monotonic() + 0.001)
    finally:
        ok = service.shutdown() if service else True
        publish(force=True)
        conn.close()
    sys.exit(0 if ok else EXIT_NOT_IDLE)


def _rescue_idle(drv, log) -> bool:
    guard = GuardedDriver(drv, ("setDeviceToIdle",))
    for _ in range(IDLE_ATTEMPTS):
        status = int(guard.setDeviceToIdle())
        log(f"rescue: setDeviceToIdle() -> status {status}")
        if status == 0:
            return True
    return False


def _rescue(drv, options: dict) -> bool:
    if not _rescue_idle(drv, print):
        return False
    try:
        restore_snapshot(drv, data_dir(options) / SNAPSHOT_NAME, print)
    except Exception as e:  # noqa: BLE001 - idle is what matters; the record stays for the next start
        print(f"rescue: temporary limits NOT restored: {e}")
    return True


def run_rescue(options: dict) -> None:
    for sig in (signal.SIGINT, signal.SIGHUP):
        signal.signal(sig, signal.SIG_IGN)  # a second Ctrl+C must not stop the rescue
    connector = make_connector(options)
    ok = False
    with connector(options["port"], None) as opened:
        ok = _rescue(opened[0], options)
        del opened
    sys.exit(0 if ok else EXIT_NOT_IDLE)
