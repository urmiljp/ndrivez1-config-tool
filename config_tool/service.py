"""The single owner of the driver: state, monitoring, and confirmed operations.

No threads and no processes here, so tests can drive it with a controlled clock.
worker.py runs it in its own process and server.py talks to that process.

Every operation that writes is two steps: plan() returns the exact calls, and
confirm() accepts that one plan once. run_pending() then executes it.
"""
from __future__ import annotations

import collections
import datetime as dt
import gc
import math
import pathlib
import re
import secrets
import time
from dataclasses import dataclass
from typing import Callable

from config_tool.driver.vendor_tables import CONTROLLER_STATE_NAMES, NODE_ID_MAX, error_name
from config_tool import actions, motion, profiles
from config_tool.registry import GROUPS
from config_tool.safety import motion_lock
from config_tool.safety.limits import LIMITS, SafetyLimits, kt_nm_per_amp, limits_for, same_gain
from config_tool.safety.watchdog import Watchdog
from config_tool.driver.calibrate_driver import STATE_IDLE, Abort, Expect
from config_tool.driver.setup_driver import GuardedDriver, config_from_profile, erase

PLAN_TTL_S = 30.0
REBOOT_WAIT_S = 2.0
RECONNECT_TIMEOUT_S = 15.0
SLOW_EVERY_S = 0.5
MAX_COMM_FAILURES = 20
IDLE_ATTEMPTS = 3
PORT_RE = re.compile(r"^/dev/tty(ACM|USB)\d{1,3}$")
NO_IDLE_ALERT = "COULD NOT CONFIRM IDLE: DISCONNECT THE BATTERY"


class UserError(Exception):
    """A request that cannot be carried out; the message is shown to the user."""


def _is_node_id(value) -> bool:
    return isinstance(value, int) and not isinstance(value, bool) and 0 <= value <= NODE_ID_MAX


@dataclass
class Plan:
    id: str
    action: str
    title: str
    calls: list[str]
    warnings: list[str]
    confirm_word: str | None
    run: Callable[[], str]
    blockers: Callable[[], list[str]]
    created: float
    estop_count: int

    def public(self) -> dict:
        return {"plan_id": self.id, "action": self.action, "title": self.title, "calls": self.calls,
                "warnings": self.warnings, "confirm_word": self.confirm_word, "expires_s": PLAN_TTL_S}


class DriverService:
    def __init__(self, connector, *, port: str = "/dev/ttyACM0",
                 profile_id: str = profiles.DEFAULT_ID, limits: SafetyLimits = LIMITS,
                 clock=time.monotonic, sleep=time.sleep, estop_count=lambda: 0, heartbeat_age=lambda: 0.0,
                 pump=lambda: None, publish=lambda: None, stop_requested=lambda: False,
                 builtin_dir=profiles.BUILTIN_DIR, user_dir=profiles.USER_DIR,
                 data_dir: pathlib.Path | None = None, behaviour_path=motion_lock.RECORD_PATH):
        self.connector = connector
        self.port, self.limits = port, limits
        self.clock, self.sleep = clock, sleep
        self.estop_count, self.heartbeat_age = estop_count, heartbeat_age
        self.pump, self.publish, self.stop_requested = pump, publish, stop_requested
        self.builtin_dir, self.user_dir = builtin_dir, user_dir
        self.data_dir = pathlib.Path(data_dir) if data_dir else None
        self._log_file = None
        if self.data_dir:
            self.data_dir.mkdir(parents=True, exist_ok=True)
            self._log_file = self.data_dir / f"session-{dt.datetime.now():%Y%m%d-%H%M%S}.log"
        self.log_lines: collections.deque = collections.deque(maxlen=50)  # the page; the file has all
        self.profile_id = profile_id
        self._load_profiles()
        self.behaviour_path = behaviour_path
        self._cm = None
        self._drv = None
        self.motion: motion.MotionSession | None = None  # set from activation until idle is confirmed
        self.watchdog: Watchdog | None = None
        self.motion_info: dict = {}
        self._stop_pending: str | None = None
        self._reread = False
        self.allowed: set[str] = set()
        self.locked: list[str] = []
        self.busy: str | None = None
        self.alert: str | None = None
        self.last_result: dict | None = None
        self.calibration_failed = False
        self.unsaved = False  # applied or calibrated through this tool, and not yet saved
        self._plan: Plan | None = None
        self._pending: Plan | None = None
        self._estop_seen = estop_count()
        self._estop_at_start = self._estop_seen
        self._results = 0
        self._clear_readings()

    # -- bookkeeping -------------------------------------------------------------
    def log(self, message) -> None:
        stamp = f"{dt.datetime.now():%H:%M:%S}"
        self.log_lines.append({"t": stamp, "msg": str(message)})
        if self._log_file:
            with self._log_file.open("a", encoding="utf-8") as f:
                f.write(f"{stamp} {message}\n")

    def _clear_readings(self) -> None:
        self.info: dict | None = None
        self.settings: dict = {}
        self.settings_errors: dict = {}
        self.telemetry: dict = {}
        self.turns_deg = 0.0
        self._enc_prev: int | None = None
        self.progress: dict | None = None
        self.comm_error: str | None = None
        self._failures = 0
        self._slow_at = float("-inf")

    def _load_profiles(self) -> None:
        self.profiles, self.profile_problems = profiles.load_all(self.builtin_dir, self.user_dir)
        if self.profile_id not in self.profiles:
            self.profile_id = profiles.DEFAULT_ID
        if self.profile_id not in self.profiles:
            raise RuntimeError(f"built-in profile is unusable: {self.profile_problems}")

    @property
    def profile(self) -> profiles.Profile:
        return self.profiles[self.profile_id]

    def motion_limits(self) -> SafetyLimits:
        """The limits in force: those of the running session, otherwise the selected preset's."""
        return self.motion.limits if self.motion is not None else limits_for(self.profile, self.limits)

    @property
    def expect(self) -> Expect:
        return Expect.from_profile(self.profile)

    @property
    def connected(self) -> bool:
        return self._drv is not None

    @property
    def snapshot_path(self) -> pathlib.Path | None:
        return self.data_dir / motion.SNAPSHOT_NAME if self.data_dir else None

    @property
    def restore_pending(self) -> bool:
        """Temporary motion limits were applied and have not been confirmed restored."""
        return self.motion is None and self.snapshot_path is not None and self.snapshot_path.exists()

    def _refresh_gate(self) -> None:
        self.allowed, self.locked = motion_lock.gate(motion_lock.load(self.behaviour_path), self.info["firmware"])

    # -- connection --------------------------------------------------------------
    def connect(self, port: str | None = None, node: int | None = None) -> dict:
        if self.connected:
            raise UserError("already connected")
        port = port or self.port
        if not isinstance(port, str) or not PORT_RE.match(port):
            raise UserError("port must look like /dev/ttyACM0")
        if node is not None and not _is_node_id(node):
            raise UserError(f"node ID must be a whole number from 0 to {NODE_ID_MAX}, or empty")
        sdk = self.connector.sdk_version
        if sdk != actions.SUPPORTED_SDK:
            raise UserError(f"vendor SDK {sdk} does not match firmware {actions.SUPPORTED_FW}: "
                            f"nmotion_transport {actions.SUPPORTED_SDK} is needed (see the README)")
        self.port = port
        self._open(port, node)
        self.motion_info, self.last_result = {}, None  # they described an earlier connection
        self.unsaved = False
        self.log(f"connected: node {self.info['node']}, firmware {self.info['firmware']}")
        self.tick()
        return {}

    def _open(self, port: str, node: int | None) -> None:
        failure = None
        cm = self.connector(port, node)
        try:
            drv = cm.__enter__()[0]
        except Exception as e:  # noqa: BLE001 - shown to the user
            failure = f"could not connect on {port}: {e}"
        if failure:
            raise UserError(failure)
        self._cm, self._drv = cm, drv
        del drv
        try:
            info = actions.read_info(self._drv)
            settings, errors = actions.read_settings(self._drv)
        except Exception as e:  # noqa: BLE001
            failure = f"connected, but reading the driver failed: {e}"
        if failure:
            self._close()
            raise UserError(failure)
        self._clear_readings()
        self.info, self.settings, self.settings_errors = info, settings, errors
        self._refresh_gate()
        try:
            if self.restore_pending and motion.snapshot_already_restored(self.snapshot_path, settings):
                self.snapshot_path.unlink()
                self.log("the driver already holds its original limits; cleared the restore record")
        except (OSError, ValueError, KeyError) as e:
            self.log(f"could not check the restore record: {e}")
        if self.restore_pending:
            self.log("temporary motion limits may still be applied; use Restore limits")

    def _close(self) -> None:
        cm, self._cm, self._drv = self._cm, None, None
        self.motion = self.watchdog = self._stop_pending = None
        # The vendor library segfaults if a Driver outlives its interface.
        gc.collect()
        if cm is not None:
            try:
                cm.__exit__(None, None, None)
            except Exception as e:  # noqa: BLE001 - best-effort close
                self.log(f"warning: closing the interface raised {e!r}")

    def disconnect(self) -> dict:
        if self.connected:
            if not self.idle("disconnect") and self.motion is not None:
                raise UserError(f"still connected and retrying. {NO_IDLE_ALERT}")
            self._close()
            self._clear_readings()
            self.log("disconnected")
        self._plan = self._pending = None
        return {}

    def shutdown(self) -> bool:
        """Idle, then close. False means idle could not be confirmed."""
        ok = True
        if self.connected:
            ok = self.idle("shutting down")
            self._close()
        return ok

    # -- safety ------------------------------------------------------------------
    def idle(self, reason: str = "requested") -> bool:
        """E-STOP and every other stop path: setDeviceToIdle(), never emergencyStop().

        After motion, the temporary limits are restored, but only once idle is confirmed.
        """
        self._plan = self._pending = None
        if not self.connected:
            return True
        if not self._send_idle(reason):
            if self.motion is not None:
                self.motion_info.setdefault("stopped", reason)
                self._stop_pending = reason  # tick() keeps trying
            return False
        self._stop_pending = None
        if self.motion is not None:
            self.motion_info.setdefault("stopped", reason)
            self.motion = self.watchdog = None
            self._restore_limits()
            self._reread = True
        return True

    def _send_idle(self, reason: str) -> bool:
        drv = GuardedDriver(self._drv, ("setDeviceToIdle",))
        # While the alert stands this is retried on every poll: report the failure only once.
        report = self.log if self.alert != NO_IDLE_ALERT else lambda _message: None
        for _ in range(IDLE_ATTEMPTS):
            try:
                status = int(drv.setDeviceToIdle())
            except Exception as e:  # noqa: BLE001 - keep trying to reach idle
                report(f"setDeviceToIdle raised {e!r}")
                continue
            if status == 0:
                self.log(f"idle ({reason})")
                self.alert = None
                return True
            report(f"setDeviceToIdle returned status {status}")
        self.alert = NO_IDLE_ALERT
        report(NO_IDLE_ALERT)
        return False

    def _restore_limits(self) -> None:
        try:
            motion.restore_snapshot(self._drv, self.snapshot_path, self.log, self.clock, self.sleep)
        except Exception as e:  # noqa: BLE001 - the record stays, so writes remain blocked
            self.log(f"temporary limits NOT restored: {e}")

    def _trip(self, reason: str) -> None:
        self.motion_info["stopped"] = reason
        self.log(f"STOPPED: {reason}")
        self.idle(reason)

    def check_estop(self) -> None:
        count = self.estop_count()
        if count != self._estop_seen:
            self._estop_seen = count
            self.idle("E-STOP, Idle or hidden tab")

    # -- monitoring --------------------------------------------------------------
    def tick(self) -> None:
        self.check_estop()
        if not self.connected or self.busy:
            return
        if self._stop_pending:
            self.idle(self._stop_pending)
        failure = None
        try:
            fast = actions.read_fast(self._drv)
            slow = {}
            if self.clock() - self._slow_at >= SLOW_EVERY_S:
                slow = actions.read_slow(self._drv)
                self._slow_at = self.clock()
        except Exception as e:  # noqa: BLE001 - any failed read is a communication problem
            failure = str(e)
        # Handled outside the except block: a live traceback keeps the driver referenced while closing.
        if failure is not None:
            self._read_failed(failure)
            return
        self._failures, self.comm_error = 0, None
        self.telemetry.update(fast)
        self.telemetry.update(slow)
        self._count_turns(fast["enc_raw"])
        if self.motion is not None and not self._stop_pending:
            reason = self.watchdog.check(self.telemetry, self.clock())
            if reason is None and self.heartbeat_age() > self.limits.heartbeat_timeout_s:
                reason = "the browser stopped responding (tab hidden or closed)"
            if reason:
                self._trip(reason)
        if self._reread and self.motion is None:
            self._reread = False
            self.settings, self.settings_errors = actions.read_settings(self._drv)

    def _read_failed(self, failure: str) -> None:
        self._failures += 1
        self.comm_error = failure
        self._slow_at = float("-inf")
        if self.motion is not None:
            if not self._stop_pending:  # otherwise idle was already retried in this poll
                self._trip(f"a read failed: {failure}")  # any bad status stops the motor at once
        elif self._failures >= MAX_COMM_FAILURES:
            message = f"lost the driver after {self._failures} failed reads: {failure}"
            self.log(message)
            self.disconnect()
            self._report("connection", False, message)

    def _report(self, action: str, ok: bool, message: str) -> None:
        self._results += 1
        self.last_result = {"seq": self._results, "action": action, "ok": ok, "message": message}

    def _count_turns(self, raw: int) -> None:
        resolution = self.settings.get("motor_encoder", {}).get("resolution")
        if not resolution:
            return
        if self._enc_prev is not None:
            delta = (raw - self._enc_prev + resolution // 2) % resolution - resolution // 2
            self.turns_deg += delta * 360.0 / resolution
        self._enc_prev = raw

    def reset_turns(self) -> dict:
        self.turns_deg = 0.0
        return {}

    def _require_free(self) -> None:
        if self.busy:
            raise UserError(f"busy: {self.busy}")
        if self.motion is not None:
            raise UserError("stop the motion first")

    # -- profiles ----------------------------------------------------------------
    def select_profile(self, profile_id: str) -> dict:
        self._require_free()
        if profile_id not in self.profiles:
            raise UserError("unknown profile")
        self.profile_id = profile_id
        self._plan = None
        return {}

    def import_profile(self, text: str) -> dict:
        self._require_free()
        if not isinstance(text, str):
            raise UserError("no file content")
        try:
            p = profiles.import_profile(text, self.builtin_dir, self.user_dir)
        except (profiles.ProfileError, OSError) as e:
            raise UserError(f"import rejected: {e}") from e
        self._load_profiles()
        self.log(f"imported profile {p.id}")
        self.select_profile(p.id)
        return {"id": p.id}

    def export_profile(self, profile_id: str) -> dict:
        if profile_id not in self.profiles:
            raise UserError("unknown profile")
        return {"filename": f"{profile_id}.json", "text": profiles.dumps(self.profiles[profile_id].data)}

    def export_driver(self, name: str) -> dict:
        """A new profile file made from the settings read off the driver."""
        if not self.connected or not self.settings:
            raise UserError("connect to the driver first")
        self._require_free()
        if self.restore_pending:  # the file would carry the temporary current limit
            raise UserError("restore the temporary motion limits first")
        if not isinstance(name, str):
            raise UserError("name is required")
        lo, hi = self.profile.supply
        bus = self.settings.get("dc_bus")
        if bus:
            lo, hi = max(lo, bus["undervoltage_v"]), min(hi, bus["overvoltage_v"])
        try:
            data = profiles.export(self.settings, name, (lo, hi), self.info["firmware"],
                                   "Exported from the driver. Check the supply window and motion limits before use.",
                                   self._exported_motion())
        except profiles.ProfileError as e:
            raise UserError(f"the driver settings do not make a valid profile: {e}") from e
        return {"filename": f"{profiles.slug(name)}.json", "text": profiles.dumps(data)}

    def _exported_motion(self) -> dict | None:
        """The selected preset's motion limits, made to fit the driver's settings."""
        if self.profile.motion is None:
            return None
        motion_block = dict(self.profile.motion)
        motor = self.settings.get("motor")
        if motor:  # rounded down, so that it still passes validation
            possible = math.floor(profiles.max_torque_nm(motor) * 1e4) / 1e4
            motion_block["max_torque_nm"] = min(motion_block["max_torque_nm"], possible)
        driver = self.settings.get("velocity_gains")
        preset = self.profile.settings.get("velocity_gains")
        if not (driver and preset and same_gain(driver["vel_gain"], preset["vel_gain"])):
            motion_block.pop("velocity_integrator", None)  # it was chosen for another velocity gain
        return motion_block

    # -- blockers ----------------------------------------------------------------
    def link_blockers(self) -> list[str]:
        """What stops any write at all."""
        if not self.connected:
            return ["not connected"]
        out = []
        if self.busy:
            out.append(f"busy: {self.busy}")
        if self.info["firmware"] != actions.SUPPORTED_FW:
            out.append(f"writing is only supported on firmware {actions.SUPPORTED_FW}")
        if self.motion is not None:
            out.append("motion is active")
        return out

    def write_blockers(self) -> list[str]:
        """What stops writing settings. A temporary current cap must never reach EEPROM."""
        out = self.link_blockers()
        if self.connected and self.restore_pending:
            out.append("restore the temporary motion limits first")
        return out

    def restore_blockers(self) -> list[str]:
        out = self.link_blockers()
        if self.connected and not self.restore_pending:
            out.append("there is nothing to restore")
        return out

    def calibrate_blockers(self) -> list[str]:
        out = self.write_blockers()
        if not self.connected:
            return out
        mismatched = actions.calibration_mismatches(self.settings, self.profile)
        if mismatched:
            out.append(f"apply the profile first; these differ: {', '.join(mismatched)}")
        if self.telemetry.get("error"):
            out.append(f"clear error {self.telemetry['error']} ({self.telemetry['error_name']}) first")
        return out

    def activate_blockers(self) -> list[str]:
        out = self.write_blockers()
        if not self.connected:
            return out
        t = self.telemetry
        if self.snapshot_path is None:
            out.append("no data folder for the restore record")
        if not (t.get("calibrated") and t.get("encoder_ready")):
            out.append("calibrate the driver first")
        if self.calibration_failed:
            out.append("the last calibration did not pass")
        if t.get("error"):
            out.append(f"clear error {t['error']} ({t.get('error_name')}) first")
        if t.get("state") != STATE_IDLE:
            out.append("driver is not idle")
        mismatched = actions.calibration_mismatches(self.settings, self.profile)
        if mismatched:
            out.append(f"apply the profile first; these differ: {', '.join(mismatched)}")
        if not self.allowed:
            out += self.locked
        return out

    def node_id_blockers(self) -> list[str]:
        out = self.write_blockers()
        if self.connected and self.telemetry.get("state") != STATE_IDLE:
            out.append("driver is not idle")
        return out

    def save_blockers(self) -> list[str]:
        out = self.write_blockers()
        if not self.connected:
            return out
        if self.calibration_failed:
            out.append("the last calibration did not pass")
        if self.telemetry.get("error"):
            out.append(f"driver reports error {self.telemetry['error']} ({self.telemetry['error_name']})")
        if self.telemetry.get("state") != STATE_IDLE:
            out.append("driver is not idle")
        if any(self.settings.get("startup", {}).values()):
            out.append("power-on behaviour would energize the motor; turn it off first")
        return out

    # -- plans -------------------------------------------------------------------
    def clear_errors(self) -> dict:
        blockers = self.link_blockers()
        if blockers:
            raise UserError("; ".join(blockers))
        status = int(GuardedDriver(self._drv, ("clearDriverErrors",)).clearDriverErrors())
        self.log(f"clearDriverErrors() -> status {status}")
        if status != 0:
            raise UserError(f"clearDriverErrors returned status {status}")
        self.tick()
        return {}

    def plan(self, action: str, params: dict | None = None) -> dict:
        builders = self._plan_builders()
        if action not in builders:
            raise UserError("unknown action")
        self.check_estop()
        self._require_free()
        if self.connected:
            self.settings, self.settings_errors = actions.read_settings(self._drv)
            self._slow_at = float("-inf")
            self.tick()
        plan = builders[action](params or {})
        blockers = plan.blockers()
        if blockers:
            raise UserError("; ".join(blockers))
        self._plan = plan
        return plan.public()

    def _plan_builders(self) -> dict:
        return {"apply": self._plan_apply, "save": self._plan_save, "erase": self._plan_erase,
                "calibrate": self._plan_calibrate, "activate": self._plan_activate, "restore": self._plan_restore,
                "node_id": self._plan_node_id}

    def _new_plan(self, action, title, calls, run, blockers=None, warnings=(), confirm_word=None) -> Plan:
        return Plan(secrets.token_hex(8), action, title, calls, list(warnings), confirm_word, run,
                    blockers or self.write_blockers, self.clock(), self.estop_count())

    def confirm(self, plan_id: str, typed: str = "") -> dict:
        self.check_estop()
        plan = self._plan
        if plan is None or plan.id != plan_id:
            raise UserError("this confirmation is no longer valid; start the action again")
        if self.clock() - plan.created > PLAN_TTL_S:
            self._plan = None
            raise UserError("confirmation expired; start the action again")
        if plan.estop_count != self.estop_count():
            self._plan = None
            raise UserError("stopped since this was prepared (E-STOP, Idle or hidden tab); start the action again")
        if plan.confirm_word and typed != plan.confirm_word:
            raise UserError(f"type {plan.confirm_word} to confirm")
        blockers = plan.blockers()
        if blockers:
            self._plan = None
            raise UserError("; ".join(blockers))
        self._plan, self._pending = None, plan
        return {"accepted": True}

    def run_pending(self) -> None:
        plan, self._pending = self._pending, None
        if plan is None:
            return
        self.busy, self.progress = plan.action, None
        self._estop_at_start = plan.estop_count
        self.log(f"start: {plan.title}")
        self.publish()
        try:
            if plan.estop_count != self.estop_count():
                raise Abort("E-STOP was pressed")
            ok, message = True, plan.run()
        except Exception as e:  # noqa: BLE001 - every failure is reported and the driver idled
            ok, message = False, str(e) or type(e).__name__
        finally:
            self.busy = None
        if not ok and plan.action == "calibrate":
            self.calibration_failed = True
        if ok and plan.action in ("apply", "calibrate"):
            self.unsaved = True
        elif ok and plan.action in ("save", "erase"):
            self.unsaved = False
        if not ok:
            self.idle(f"{plan.action} failed")
        self._report(plan.action, ok, message)
        self.log(("done: " if ok else "FAILED: ") + message)
        if self.motion is not None:
            # No long re-read while energized: the watchdog starts from here.
            self.watchdog.reset(self.clock())
            self._slow_at = float("-inf")
            self.tick()
        elif self.connected:
            self.settings, self.settings_errors = actions.read_settings(self._drv)
            self._slow_at = float("-inf")
            self._enc_prev = None
            self.tick()
        self.publish()

    # -- apply -------------------------------------------------------------------
    def _plan_apply(self, params: dict) -> Plan:
        if not self.connected:
            raise UserError("not connected")
        use_profile = params.get("use_profile") is True
        wanted = self.profile.settings if use_profile else params.get("values")
        if not wanted or not isinstance(wanted, dict):
            raise UserError("no values to apply")
        warnings = []
        unsupported = [k for k in wanted if k in {g.key for g in GROUPS} and k not in self.settings]
        if unsupported:
            warnings.append(f"Skipped, not readable on this driver: {', '.join(unsupported)}")
            wanted = {k: v for k, v in wanted.items() if k not in unsupported}
        rows, errors = actions.apply_rows(self.settings, wanted)
        if errors:
            raise UserError("; ".join(errors))
        if not rows:
            raise UserError("the driver already has these values")
        for r in rows:
            if r["set"] == "enableBrakeResistor":
                warnings.append(f"Enables a brake resistor of {r['args'][0]:g} Ω: continue only if a resistor of "
                                "that value is wired to the driver.")
            if r["needs_calibration"]:
                warnings.append(f"{r['set']}: calibration will probably need to be repeated (not verified).")
        before = {r["group"]: dict(self.settings[r["group"]]) for r in rows}

        def run() -> str:
            current, _ = actions.read_settings(self._drv)
            if any(current.get(k) != v for k, v in before.items()):
                raise Abort("driver settings changed since this was prepared; nothing written")
            actions.run_apply(self._drv, self.connector.sdk_version, rows, self.expect, self.log)
            return f"applied {len(rows)} setting(s) to RAM and verified them; not saved"

        calls = [actions.fmt_call(r["set"], r["args"]) for r in rows]
        return self._new_plan("apply", f"Apply {len(rows)} setting(s) to RAM", calls, run, warnings=warnings)

    # -- save / erase ------------------------------------------------------------
    def _wait(self, seconds: float) -> None:
        """A sleep that keeps the UI informed. Not interruptible: used around EEPROM writes."""
        end = self.clock() + seconds
        while True:
            self.pump()
            self.publish()
            left = end - self.clock()
            if left <= 0:
                return
            self.sleep(min(0.1, left))

    def _reconnect(self, node: int | None = None, after: str = "the reboot") -> None:
        port = self.port
        self._close()
        deadline = self.clock() + RECONNECT_TIMEOUT_S
        self._wait(REBOOT_WAIT_S)
        while True:
            try:
                self._open(port, node)
                return
            except UserError as e:
                if self.clock() >= deadline:
                    raise Abort(f"driver did not come back after {after}: {e}") from e
            self._wait(1.0)

    def _plan_save(self, _params: dict) -> Plan:
        warnings = ["Every setting now in the driver's RAM becomes permanent."]
        if self.connected:
            changed = profiles.diff(self.profile.settings, self.settings)
            if changed:
                warnings.append(f"These differ from profile '{self.profile.name}': {', '.join(changed)}")
            if not (self.telemetry.get("calibrated") and self.telemetry.get("encoder_ready")):
                warnings.append("Calibration is not complete: no usable calibration will be saved.")

        def run() -> str:
            before, _ = actions.read_settings(self._drv)
            node = actions.read_info(self._drv)["node"]
            actions.run_save(self._drv, self.connector.sdk_version, self.expect, self._wait, self.log)
            self._reconnect()
            if self.info["node"] != node:
                raise Abort(f"after the reboot the node ID is {self.info['node']}, not {node}")
            lost = profiles.diff(before, self.settings)
            if lost:
                raise Abort(f"after the reboot these settings differ from what was saved: {lost}")
            motor = actions.read_slow(self._drv)
            return (f"saved and verified after reboot (motor calibrated: {motor['calibrated']}, "
                    f"encoder ready: {motor['encoder_ready']})")

        return self._new_plan("save", "Save to EEPROM and reboot", ["saveConfigurations()", "rebootDriver()"],
                              run, self.save_blockers, warnings)

    def _plan_erase(self, _params: dict) -> Plan:
        def run() -> str:
            erase(self._drv, self.connector.sdk_version, True, self._wait, self.log, self.expect)
            self._reconnect()
            self.calibration_failed = False
            return "factory settings restored; apply a profile and calibrate before use"

        return self._new_plan("erase", "Restore factory settings", ["eraseConfigurations()", "rebootDriver()"], run,
                              warnings=["All settings and the calibration are lost.",
                                        "The node ID returns to 0."],
                              confirm_word="ERASE")

    # -- node ID -----------------------------------------------------------------
    def _plan_node_id(self, params: dict) -> Plan:
        blockers = self.node_id_blockers()
        if blockers:
            raise UserError("; ".join(blockers))
        new, old = params.get("node_id"), self.info["node"]
        if not _is_node_id(new):
            raise UserError(f"node ID must be a whole number from 0 to {NODE_ID_MAX}")
        if new == old:
            raise UserError(f"the driver already has node ID {new}")

        def run() -> str:
            before, _ = actions.read_settings(self._drv)
            actions.run_set_node_id(self._drv, self.connector.sdk_version, new, self.expect, self.log)
            self._reconnect_as(new, old)
            self.unsaved = True
            changed = profiles.diff(before, self.settings)
            if changed:
                raise Abort(f"node ID is now {new}, but these settings changed during the reconnect: {changed}; "
                            "check them before saving")
            return f"node ID changed from {old} to {new} and read back; it is not saved until you use Save to EEPROM"

        return self._new_plan(
            "node_id", f"Change the node ID from {old} to {new}", [actions.fmt_call("setNodeId", [new])], run,
            self.node_id_blockers,
            ["The tool then reconnects with the new ID and reads it back.",
             "The new ID is lost at power-off unless you use Save to EEPROM afterwards.",
             f"Anything that addresses node {old} must be changed to {new}.",
             f"No other device on the same CAN bus may use node ID {new}."], "CHANGE")

    def _reconnect_as(self, new: int, old: int) -> None:
        """Reopen the link under the new node ID, or say where the driver was left."""
        failure = None
        try:
            self._reconnect(new, "the node ID change")
        except Abort as e:
            failure = str(e)
        if failure is None:
            if self.info["node"] != new:
                raise Abort(f"reconnected, but the driver reports node ID {self.info['node']}, not {new}")
            return
        try:
            self._open(self.port, old)
        except UserError:
            raise Abort(f"{failure}. Nothing was saved: power-cycle the driver, then press Connect") from None
        raise Abort(f"the node ID was not changed: the driver still answers as node {old}")

    # -- calibration -------------------------------------------------------------
    def _check_abort(self) -> None:
        if self.stop_requested():
            raise Abort("the tool is shutting down")
        if self.estop_count() != self._estop_at_start:
            raise Abort("E-STOP pressed")
        if self.heartbeat_age() > self.limits.heartbeat_timeout_s:
            raise Abort("the browser stopped responding (tab hidden or closed)")

    def _abortable_sleep(self, seconds: float) -> None:
        self.pump()
        self.publish()
        self._check_abort()
        self.sleep(seconds)

    def _on_sample(self, sample: dict) -> None:
        self.progress = {k: sample[k] for k in ("t", "state", "motor_pos_rot", "id_a", "bus_a", "temp_c")}
        self.telemetry.update({k: sample[k] for k in ("state", "error", "bus_v", "bus_a", "temp_c", "id_a", "iq_a",
                                                      "calibrated", "armed", "encoder_ready", "motor_pos_rot")})
        self.telemetry["state_name"] = CONTROLLER_STATE_NAMES.get(sample["state"], f"STATE_{sample['state']}")
        self.telemetry["error_name"] = error_name(sample["error"])
        for stale in ("pos_deg", "vel_dps", "torque_nm"):  # not read while calibrating
            self.telemetry.pop(stale, None)
        self.pump()
        self.publish()
        self._check_abort()

    def _plan_calibrate(self, _params: dict) -> Plan:
        def run() -> str:
            self._check_abort()
            expect = config_from_profile(self.profile)["expect"]
            report = actions.run_calibration(self._drv, self.connector.sdk_version, expect, self.clock,
                                             self._abortable_sleep, self.log, self._on_sample)
            self.calibration_failed = False
            return (f"calibration passed in {report['run']['duration_s']:.1f} s; "
                    "it is not saved until you use Save to EEPROM")

        return self._new_plan(
            "calibrate", "Calibrate motor and encoder", ["runCalibrationSequence()", "setDeviceToIdle()"], run,
            self.calibrate_blockers,
            ["THE MOTOR TURNS BY ITSELF. The rotor must be free and nothing may touch it.",
             "E-STOP or hiding this tab aborts it.", "Nothing is saved."], "GO")

    # -- motion ------------------------------------------------------------------
    def _plan_activate(self, _params: dict) -> Plan:
        blockers = self.activate_blockers()
        if blockers:
            raise UserError("; ".join(blockers))
        current = {k: dict(v) for k, v in self.settings.items()}
        limits = self.motion_limits()  # fixed for the session; changing the preset drops this plan

        def run() -> str:
            self._check_abort()
            self.motion_info = {}
            self.watchdog = Watchdog(limits, self.profile.supply, self.clock())
            # Assigned before activating, so that any failure goes through idle() and restores.
            self.motion = motion.MotionSession(
                self._drv, self.connector.sdk_version, self.expect, self.snapshot_path, limits,
                self.clock, self.sleep, self.log, self._check_abort, mode_gains=True)
            hold = self.motion.activate()
            self.settings.update(motion.temporary_values(current, limits))
            held = f"holding {hold % 360.0:.1f}°"
            self.motion_info = {"cap_a": self.motion.cap_a, "command": held, "notes": []}
            return f"active, {held}, current limited to {self.motion.cap_a:g} A"

        cap = motion.cap_current_a(current["motor"], limits)
        torque = cap * kt_nm_per_amp(current["motor"]["kv"])
        return self._new_plan(
            "activate", "Activate the motor", motion.activation_calls(current, limits), run,
            self.activate_blockers,
            ["The motor energizes and holds its present position. Keep hands off until it is holding.",
             f"Limits from preset '{self.profile.name}': up to {limits.max_vel_dps:g} °/s and "
             f"{limits.max_torque_nm:g} Nm.",
             f"Current is limited to {cap:g} A (about {torque:.3g} Nm); position gain "
             f"{current['position_gain']['pos_gain']:g}.",
             f"Unlocked: {', '.join(sorted(self.allowed))}. {' '.join(self.locked)}".strip(),
             "Stopping sends setDeviceToIdle(), then restores the present current limit and gains.",
             "If the USB cable is pulled or the PC freezes, the tool cannot stop the motor. "
             "Be ready to disconnect power."], "GO")

    def _plan_restore(self, _params: dict) -> Plan:
        blockers = self.restore_blockers()
        if blockers:
            raise UserError("; ".join(blockers))

        def run() -> str:
            motion.restore_snapshot(self._drv, self.snapshot_path, self.log, self.clock, self.sleep)
            return "original current limit and gains restored (RAM)"

        return self._new_plan("restore", "Restore the limits from before activation",
                              motion.restore_calls(self.snapshot_path), run, self.restore_blockers)

    def motion_command(self, mode: str, params: dict) -> dict:
        self.check_estop()
        if self.motion is None or self._stop_pending or self.busy:
            raise UserError("motion is not active")
        if self.heartbeat_age() > self.limits.heartbeat_timeout_s:
            self._trip("the browser stopped responding (tab hidden or closed)")
            raise UserError("motion stopped: the browser stopped responding")
        if mode not in motion.MODES:
            raise UserError("unknown motion mode")
        if motion.MODES[mode].family not in self.allowed:
            raise UserError("; ".join(self.locked) or "this mode is locked")
        try:
            position = actions.read_fast(self._drv)["pos_deg"]
            turn = ""
            if isinstance(params, dict) and "angle" in params:  # typed as 0..360, sent as a position
                target = motion.angle_target(params["angle"], position)
                turn = f"to {params['angle']:g}° (turns {target - position:+.1f}°): "
                params = {**params, "angle": target}
            call, notes = self.motion.send(mode, params, position)
        except ValueError as e:  # rejected before anything was sent
            raise UserError(str(e)) from e
        except Exception as e:  # noqa: BLE001 - a failed command stops the motor
            self._trip(f"command failed: {e}")
            raise UserError(f"motion stopped: {e}") from e
        self.watchdog.torque_mode(motion.MODES[mode].family == "torque")
        self.motion_info.update(command=turn + call, notes=notes)
        return {"call": call, "notes": notes}

    # -- guidance ----------------------------------------------------------------
    def next_step(self) -> dict | None:
        """The one thing to do now, for the page header; `tab` is where to do it.

        Advice only: what is actually allowed is decided by the blockers.
        """
        def step(text: str, tab: str | None = None) -> dict:
            return {"text": text, "tab": tab}

        if self.alert or self.comm_error:
            return None  # the fault message says what to do
        if self.busy == "calibrate":
            return step("Calibrating. Keep clear of the rotor and keep this page visible.", "calibration")
        if self.busy:
            return step("Wait for the present operation to finish.")
        if not self.connected:
            return step("Choose the serial port and press Connect.")
        if self.info["firmware"] != actions.SUPPORTED_FW:
            return step(f"Firmware {self.info['firmware']} is read only here; writing needs {actions.SUPPORTED_FW}.")
        if self.motion is not None:
            return step("Send a command. Stop, Esc or Space stops the motor.", "motion")
        if self.restore_pending:
            return step("Press Restore limits: temporary motion limits may still be on the driver.", "motion")
        if self.telemetry.get("error"):
            return step("Press Clear errors.", "calibration")
        mismatched = actions.calibration_mismatches(self.settings, self.profile)
        if mismatched:
            return step(f"Apply the profile. Setting groups that differ and block calibration: {len(mismatched)}.",
                        "settings")
        if self.calibration_failed:
            return step("The last calibration did not pass. Calibrate again.", "calibration")
        if not (self.telemetry.get("calibrated") and self.telemetry.get("encoder_ready")):
            return step("Calibrate the motor.", "calibration")
        if self.unsaved and not self.save_blockers():
            return step("Save to EEPROM to keep the changes, or go to Motion and Activate.", "settings")
        if not self.allowed:
            return step("Motion is locked until the safety probes pass.", "motion")
        blockers = self.activate_blockers()
        if blockers:
            return step(f"Before Activate: {blockers[0]}.", "motion")
        differs = len(profiles.diff(self.profile.settings, self.settings))
        note = f" Setting groups that differ from the profile: {differs}." if differs else ""
        return step(f"Press Activate.{note}", "motion")

    # -- state -------------------------------------------------------------------
    def state(self) -> dict:
        limits = self.motion_limits()
        return {
            "connected": self.connected,
            "port": self.port,
            "info": self.info,
            "busy": self.busy,
            "alert": self.alert,
            "comm_error": self.comm_error,
            "telemetry": self.telemetry,
            "turns_deg": self.turns_deg,
            "settings": self.settings,
            "settings_errors": self.settings_errors,
            "profile_id": self.profile_id,
            "profiles": [{"id": p.id, "name": p.name, "builtin": p.builtin, "settings": p.settings}
                         for p in self.profiles.values()],
            "profile_problems": self.profile_problems,
            "differs": profiles.diff(self.profile.settings, self.settings) if self.connected else [],
            "blockers": {"write": self.write_blockers(), "save": self.save_blockers(),
                         "link": self.link_blockers(), "restore": self.restore_blockers(),
                         "node_id": self.node_id_blockers(),
                         "activate": self.activate_blockers(), "calibrate": self.calibrate_blockers()},
            "active": self.motion is not None,
            "motion": {**self.motion_info, "allowed": sorted(self.allowed), "locked": self.locked,
                       "restore_pending": self.connected and self.restore_pending},
            "limits": {"preset": self.profile.name, "from_preset": self.profile.motion is not None,
                       "max_speed_dps": limits.max_vel_dps, "max_torque_nm": limits.max_torque_nm},
            "ranges": motion.input_ranges(limits),
            "progress": self.progress,
            "last_result": self.last_result,
            "next_step": self.next_step(),
            "log": list(self.log_lines),
        }
