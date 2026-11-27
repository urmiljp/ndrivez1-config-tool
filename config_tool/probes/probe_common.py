"""Shared harness for the motion probes. THE MOTOR ENERGIZES when a probe runs with --go.

Every probe activates through config_tool.motion.MotionSession (the same temporary
limits as the GUI), asks for a typed "go" before each energizing step, and on any
exit path sends idle, restores the limits and closes the interface.

Results go to docs/driver_behaviour.json and .md, which decide what the GUI unlocks.
"""
from __future__ import annotations

import argparse
import dataclasses
import datetime as dt
import gc
import json
import pathlib
import signal
import sys
import time

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from config_tool import actions, motion, profiles  # noqa: E402
from config_tool.worker import data_dir, make_connector  # noqa: E402
from config_tool.safety import motion_lock  # noqa: E402
from config_tool.safety.limits import LIMITS, limits_for  # noqa: E402
from config_tool.safety.watchdog import Watchdog  # noqa: E402
from config_tool.driver.calibrate_driver import Abort, Expect, read  # noqa: E402
from config_tool.driver.setup_driver import GuardedDriver  # noqa: E402

NOT_IDLE = "COULD NOT CONFIRM IDLE: DISCONNECT THE BATTERY"
REOPEN_TIMEOUT_S = 15.0


class Probe:
    def __init__(self, connector, port: str, expect: Expect, snapshot_path: pathlib.Path, ask=input, log=print,
                 clock=time.monotonic, sleep=time.sleep, limits=LIMITS, previous: dict | None = None):
        self.connector, self.port, self.expect = connector, port, expect
        self.snapshot_path = pathlib.Path(snapshot_path)
        self.ask, self.log, self.clock, self.sleep, self.limits = ask, log, clock, sleep, limits
        self.previous = previous or {}  # the stored result of this probe
        self._cm = None
        self.drv = None
        self.energized = False

    # -- link --------------------------------------------------------------------
    def open(self) -> None:
        deadline = self.clock() + REOPEN_TIMEOUT_S
        while True:
            try:
                cm = self.connector(self.port, None)
                self.drv = cm.__enter__()[0]
                self._cm = cm
                return
            except Exception as e:  # noqa: BLE001 - retry, then report
                if self.clock() >= deadline:
                    if self.energized:
                        self.log(NOT_IDLE)
                    raise Abort(f"could not open the driver: {e}") from e
                self.sleep(1.0)

    def close(self) -> None:
        cm, self._cm, self.drv = self._cm, None, None
        gc.collect()  # a Driver that outlives its interface segfaults the vendor library
        if cm is not None:
            cm.__exit__(None, None, None)

    @property
    def sdk(self) -> str:
        return self.connector.sdk_version

    def guard(self, *allowed: str) -> GuardedDriver:
        return GuardedDriver(self.drv, allowed)

    def confirm(self, message: str) -> None:
        if self.ask(f"{message}\nType go to continue: ").strip() != "go":
            raise Abort("not confirmed")

    # -- motion ------------------------------------------------------------------
    def session(self) -> motion.MotionSession:
        return motion.MotionSession(self.drv, self.sdk, self.expect, self.snapshot_path, self.limits,
                                    self.clock, self.sleep, self.log)

    def prepare(self) -> None:
        """Temporary limits with the driver still idle. Cleanup from here on idles and restores."""
        self.energized = True
        self.session().prepare()

    def activate(self) -> tuple[float, float]:
        """(held position, temporary current limit)."""
        self.energized = True
        session = self.session()
        hold = session.activate()
        return hold, session.cap_a

    def send(self, mode: str, params: dict) -> None:
        position = actions.read_fast(self.drv)["pos_deg"]
        self.session().send(mode, params, position)

    def watch(self, seconds: float, max_speed_dps: float | None = None) -> list[dict]:
        """Sample while energized, stopping on anything the GUI watchdog would stop on."""
        # No deadline check here: slow reads must not hide the error, speed or torque checks.
        watchdog = Watchdog(dataclasses.replace(self.limits, deadline_factor=1e9),
                            (self.expect.bus_min_v, self.expect.bus_max_v), self.clock())
        end, samples = self.clock() + seconds, []
        while self.clock() < end:
            self.sleep(self.limits.period_s)
            sample = {**actions.read_fast(self.drv), **actions.read_slow(self.drv)}
            samples.append(sample)
            reason = watchdog.check(sample, self.clock())
            if not reason and max_speed_dps is not None and not abs(sample["vel_dps"]) <= max_speed_dps:
                reason = f"over speed: {sample['vel_dps']:.0f} deg/s, limit {max_speed_dps:g}"
            if reason:
                raise Abort(f"stopped: {reason}")
        return samples

    def idle(self) -> bool:
        if self.drv is None:
            if not self.energized:
                return True
            try:  # interrupted while the link was closed on purpose: reconnect to send idle
                self.open()
            except Abort as e:
                self.log(str(e))
                return False
        for _ in range(3):
            try:
                if int(self.guard("setDeviceToIdle").setDeviceToIdle()) == 0:
                    self.energized = False
                    return True
            except Exception as e:  # noqa: BLE001 - keep trying
                self.log(f"setDeviceToIdle raised {e!r}")
        self.log(NOT_IDLE)
        return False

    def stop(self) -> None:
        """Idle, then restore the limits from before activation."""
        if not self.idle():
            raise Abort(NOT_IDLE)
        motion.restore_snapshot(self.drv, self.snapshot_path, self.log, self.clock, self.sleep)

    def motor(self) -> dict:
        pole_pairs, kv, limit = read(self.guard(), "getMotorParameters")
        return {"pole_pairs": int(pole_pairs), "kv": int(kv), "current_limit_a": float(limit)}


# -- record ----------------------------------------------------------------------
def save_record(path: pathlib.Path, name: str, result: dict, firmware: str, source: str) -> None:
    record = motion_lock.load(path)
    if record.get("source") != source or record.get("firmware") != firmware:
        record = {"source": source, "firmware": firmware, "probes": {}}
    record["probes"][name] = {**result, "date": dt.datetime.now().isoformat(timespec="seconds")}
    if name == "comms_loss":
        record["persistence_reviewed"] = False  # a new measurement needs a new review
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
    lines = ["# Driver behaviour measured by the probes", "",
             f"Source: {source}. Firmware: {firmware}. Written by `config_tool/probes/probe_*.py`; "
             "`driver_behaviour.json` is what the config tool reads.", ""]
    for probe, data in record["probes"].items():
        lines += [f"## {probe}", "", "```json", json.dumps(data, indent=2), "```", ""]
    path.with_suffix(".md").write_text("\n".join(lines), encoding="utf-8")


def _interrupt(signum, _frame):
    raise KeyboardInterrupt(f"signal {signum}")


def run_probe(name: str, plan: str, body, argv=None, extra_args=()) -> int:
    """body(probe, args) -> result dict containing "passed"."""
    ap = argparse.ArgumentParser(description=plan, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--go", action="store_true", help="run it (the motor energizes)")
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--profile", default=profiles.DEFAULT_ID)
    for flag, help_text in extra_args:
        ap.add_argument(flag, action="store_true", help=help_text)
    args = ap.parse_args(argv)
    print(plan)
    if not (args.go or getattr(args, "verify", False)):
        print("\nNothing was sent. Add --go to run it: the motor energizes, so be ready to cut power.")
        return 0

    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, _interrupt)
    options: dict = {}
    connector = make_connector(options)
    if connector.sdk_version != actions.SUPPORTED_SDK:
        print(f"vendor SDK {connector.sdk_version}: nmotion_transport {actions.SUPPORTED_SDK} is needed "
              "(see the README)")
        return 1
    found = profiles.load_all()[0]
    record_path = motion_lock.RECORD_PATH
    preset = found[args.profile]
    probe = Probe(connector, args.port, Expect.from_profile(preset),
                  data_dir(options) / motion.SNAPSHOT_NAME, limits=limits_for(preset),
                  previous=motion_lock.load(record_path).get("probes", {}).get(name))
    firmware = None
    code = 1
    try:
        probe.open()
        firmware = actions.read_info(probe.drv)["firmware"]
        if firmware != actions.SUPPORTED_FW:
            raise Abort(f"firmware {firmware} is not supported")
        result = body(probe, args)
        code = 0 if result.get("passed") is not False else 2
    except (Abort, KeyboardInterrupt) as e:
        result = {"passed": False, "aborted": str(e) or type(e).__name__}
        print(f"ABORTED: {result['aborted']}")
    finally:
        if probe.energized:  # whatever happened above: idle, restore, close
            signal.signal(signal.SIGINT, signal.SIG_IGN)  # a second Ctrl+C must not cut this short
            try:
                probe.stop()
            except Exception as e:  # noqa: BLE001 - report and still close
                print(f"cleanup problem: {e}")
        probe.close()
    if firmware and result.get("aborted") != "not confirmed":
        save_record(record_path, name, result, firmware, "hardware")
        print(f"recorded in {record_path}")
    print(json.dumps(result, indent=2))
    return code
