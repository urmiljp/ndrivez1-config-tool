"""Motion: activation under temporary limits, clamped commands, and restoring afterwards.

Activation lowers the current limit in RAM (the only way on firmware 0.3.3 to bound
the torque of the driver's own position loop). The tuned gains, integrator included,
stay as they are. The original values are written to a snapshot file first, so they can be restored
even if this process dies. Nothing here saves to EEPROM.

Stopping is the caller's job: send setDeviceToIdle(), then restore_snapshot().
"""
from __future__ import annotations

import dataclasses
import json
import math
import os
import pathlib
import time
from dataclasses import dataclass

from config_tool import actions
from config_tool.registry import BY_KEY
from config_tool.safety.limits import LIMITS, SafetyLimits, kt_nm_per_amp, same_gain
from config_tool.safety.watchdog import STATE_CLOSED_LOOP, clamp, finite
from config_tool.driver.calibrate_driver import STATE_IDLE, Abort, Expect, read
from config_tool.driver.setup_driver import GuardedDriver, apply_settings, preflight, write

SNAPSHOT_NAME = "motion_snapshot.json"
SNAPSHOT_GROUPS = ("motor", "position_gain", "velocity_gains")
ACTIVATION_JUMP_DEG = 10.0  # more movement than this while activating aborts
SETTLE_S = 0.3
IDLE_WAIT_S = 1.0
RESTORE_CALLS = tuple(BY_KEY[k].setter for k in SNAPSHOT_GROUPS)


@dataclass(frozen=True)
class Mode:
    label: str
    setter: str
    family: str  # "position" | "velocity" | "torque": what the probe gate unlocks
    params: tuple[str, ...]  # in the order of the setter's arguments


MODES: dict[str, Mode] = {
    "position": Mode("Position", "setPositionControl", "position", ("angle", "speed")),
    "trapezoidal": Mode("Trapezoidal move", "setTrapezoidalTrajectoryControl", "position",
                        ("angle", "speed", "accel", "decel")),
    "scurve": Mode("S-curve move", "setScurveTrajectoryControl", "position", ("angle", "speed", "accel", "jerk")),
    "velocity": Mode("Velocity", "setVelocityControl", "velocity", ("velocity",)),
    "velocity_ramp": Mode("Velocity ramp", "setVelocityRampControl", "velocity", ("velocity", "ramp")),
    "torque": Mode("Torque", "setTorqueControl", "torque", ("torque", "speed")),
}
ALL_FAMILIES = frozenset(m.family for m in MODES.values())
MOTION_CALLS = ("setDeviceToActive", "setDeviceToIdle", *RESTORE_CALLS, *(m.setter for m in MODES.values()))

# key: (label, unit, default)
PARAMS = {
    "angle": ("Angle", "°", None),
    "speed": ("Speed limit", "°/s", 90.0),
    "velocity": ("Velocity", "°/s", 30.0),
    "ramp": ("Ramp rate", "°/s²", 180.0),
    "accel": ("Acceleration", "°/s²", 180.0),
    "decel": ("Deceleration", "°/s²", 180.0),
    "jerk": ("Jerk", "°/s³", 720.0),
    "torque": ("Torque", "Nm", 0.01),
}


def bounds(key: str, limits: SafetyLimits, position_deg: float) -> tuple[float, float]:
    if key == "angle":
        return position_deg - limits.max_move_deg, position_deg + limits.max_move_deg
    if key == "speed":
        return 1.0, limits.max_vel_dps
    if key == "velocity":
        return -limits.max_vel_dps, limits.max_vel_dps
    if key in ("ramp", "accel", "decel"):
        return 1.0, limits.max_accel_dps2
    if key == "jerk":
        return 1.0, limits.max_jerk_dps3
    if key == "torque":
        return -limits.max_torque_nm, limits.max_torque_nm
    raise KeyError(key)


def input_ranges(limits: SafetyLimits) -> dict:
    """{mode: {parameter: {min, max, default}}} for the page's inputs."""
    out = {}
    for key, mode in MODES.items():
        out[key] = {}
        for name in mode.params:
            default = PARAMS[name][2]
            lo, hi = (0.0, 360.0) if name == "angle" else bounds(name, mode_limits(mode, limits), 0.0)
            if mode.family == "torque" and name == "speed":
                default = hi  # a low speed limit starves the torque
            if default is not None:
                default = clamp(default, lo, hi)
            out[key][name] = {"min": lo, "max": hi, "default": default}
    return out


def angle_target(angle, position_deg: float) -> float:
    """The position nearest to `position_deg` that reads `angle` (0 to 360) within its turn.

    The driver's position counts whole turns, so an angle typed on the page is not a position.
    Refuses anything outside 0..360 rather than adjusting it. Moves at most 180 degrees.
    """
    angle = finite(angle, "Angle")
    if not 0.0 <= angle <= 360.0:
        raise ValueError(f"Angle must be from 0 to 360 °, not {angle:g}")
    position_deg = finite(position_deg, "present position")
    return position_deg + (angle - position_deg + 180.0) % 360.0 - 180.0


def mode_limits(mode: Mode, limits: SafetyLimits) -> SafetyLimits:
    """Torque mode's speed argument has its own, higher ceiling; everything else is unchanged."""
    if mode.family != "torque":
        return limits
    return dataclasses.replace(limits, max_vel_dps=limits.max_torque_speed_dps)


def build_command(mode: str, params: dict, position_deg: float,
                  limits: SafetyLimits = LIMITS) -> tuple[str, list[float], list[str]]:
    """(setter, clamped arguments, notes about what was clamped). Rejects anything not a number."""
    if mode not in MODES:
        raise ValueError("unknown motion mode")
    spec = MODES[mode]
    if not isinstance(params, dict) or set(params) != set(spec.params):
        raise ValueError(f"{spec.label} needs exactly: {', '.join(spec.params)}")
    position_deg = finite(position_deg, "present position")
    args, notes = [], []
    for key in spec.params:
        asked = finite(params[key], PARAMS[key][0])
        lo, hi = bounds(key, mode_limits(spec, limits), position_deg)
        used = clamp(asked, lo, hi)
        if used != asked:
            notes.append(f"{PARAMS[key][0]} limited from {asked:g} to {used:g} {PARAMS[key][1]}")
        args.append(used)
    return spec.setter, args, notes


def check_call(setter: str, args: list[float], limits: SafetyLimits) -> None:
    """Independent last check at the SDK boundary: refuse, never adjust."""
    mode = next(m for m in MODES.values() if m.setter == setter)
    for key, value in zip(mode.params, args):
        if key == "angle":
            if not math.isfinite(value):
                raise Abort("refusing a non-finite target")
            continue
        lo, hi = bounds(key, mode_limits(mode, limits), 0.0)
        if not lo <= value <= hi:
            raise Abort(f"refusing {setter}: {key} {value!r} is outside {lo}..{hi}")


# -- temporary limits ------------------------------------------------------------
def cap_current_a(motor: dict, limits: SafetyLimits = LIMITS) -> float:
    """Current limit that bounds torque to max_torque_nm, never above the present limit."""
    wanted = limits.max_torque_nm / kt_nm_per_amp(motor["kv"])
    return min(math.floor(wanted * 100) / 100, motor["current_limit_a"])


def temporary_values(current: dict, limits: SafetyLimits = LIMITS) -> dict:
    return {"motor": {**current["motor"], "current_limit_a": cap_current_a(current["motor"], limits)}}


def _row(key: str, values: dict) -> dict:
    g = BY_KEY[key]
    setter, args = g.call(values)
    return {"set": setter, "args": args, "get": g.getter, "expect": g.expect(values), "abs_tol": g.abs_tol}


def activation_calls(current: dict, limits: SafetyLimits = LIMITS) -> list[str]:
    calls = [actions.fmt_call(r["set"], r["args"])
             for r in (_row(k, v) for k, v in temporary_values(current, limits).items())]
    return [*calls, f"setPositionControl(<present position>, {limits.hold_vel_dps})", "setDeviceToActive()"]


def read_snapshot(path: pathlib.Path) -> dict:
    return json.loads(pathlib.Path(path).read_text(encoding="utf-8"))


def write_snapshot(path: pathlib.Path, values: dict) -> None:
    path = pathlib.Path(path)
    if path.exists():
        raise Abort("temporary limits from an earlier run are still recorded; restore them first")
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    with tmp.open("w", encoding="utf-8") as f:
        json.dump(values, f, indent=2)
        f.flush()
        os.fsync(f.fileno())
    tmp.replace(path)


def restore_calls(path: pathlib.Path) -> list[str]:
    snapshot = read_snapshot(path)
    return [actions.fmt_call(r["set"], r["args"]) for r in (_row(k, snapshot[k]) for k in SNAPSHOT_GROUPS)]


def snapshot_already_restored(path: pathlib.Path, current: dict) -> bool:
    """True when the driver already holds the original values (for example after a power cycle)."""
    snapshot = read_snapshot(path)
    return all(k in current and current[k] == snapshot[k] for k in SNAPSHOT_GROUPS)


def restore_snapshot(raw, path: pathlib.Path, log=print, clock=time.monotonic, sleep=time.sleep) -> None:
    """Put back the values recorded before activation. Refuses unless the driver is idle."""
    path = pathlib.Path(path)
    if not path.exists():
        return
    drv = GuardedDriver(raw, RESTORE_CALLS)
    deadline = clock() + IDLE_WAIT_S
    while int(read(drv, "getControllerState")) != STATE_IDLE or read(drv, "getMotorState")[1]:
        if clock() >= deadline:
            raise Abort("the driver is not idle; temporary limits were not restored")
        sleep(0.05)
    snapshot = read_snapshot(path)
    apply_settings(drv, [_row(k, snapshot[k]) for k in SNAPSHOT_GROUPS], log)
    path.unlink()
    log("original current limit and gains restored")


# -- session ---------------------------------------------------------------------
class MotionSession:
    def __init__(self, raw, sdk_version: str, expect: Expect, snapshot_path: pathlib.Path,
                 limits: SafetyLimits = LIMITS, clock=time.monotonic, sleep=time.sleep, log=print,
                 check_abort=lambda: None, mode_gains: bool = False):
        self.raw, self.sdk_version, self.expect = raw, sdk_version, expect
        self.snapshot_path = pathlib.Path(snapshot_path)
        self.limits, self.clock, self.sleep, self.log = limits, clock, sleep, log
        self.check_abort = check_abort
        self.mode_gains = mode_gains  # off for the probes, which leave the gains alone
        self.cap_a: float | None = None

    def prepare(self) -> None:
        """Record the present limits and apply the temporary ones. The driver stays idle."""
        state = preflight(GuardedDriver(self.raw), self.sdk_version, self.expect)
        if state["error"]:
            raise Abort(f"driver error {state['error']}; clear it first")
        if not (state["calibrated"] and state["encoder_ready"]):
            raise Abort("the driver is not calibrated")
        current, errors = actions.read_settings(self.raw)
        missing = [k for k in SNAPSHOT_GROUPS if k not in current]
        if missing:
            raise Abort(f"cannot read {missing}: {errors}")
        write_snapshot(self.snapshot_path, {k: current[k] for k in SNAPSHOT_GROUPS})
        temporary = temporary_values(current, self.limits)
        self.cap_a = temporary["motor"]["current_limit_a"]
        drv = GuardedDriver(self.raw, MOTION_CALLS)
        apply_settings(drv, [_row(k, v) for k, v in temporary.items()], self.log)
        calibrated = read(drv, "getMotorState")[0]
        if not (calibrated and read(drv, "getMotorEncoderState")[1]):
            raise Abort("changing the current limit cleared the calibration")

    def activate(self) -> float:
        """Apply temporary limits, command "hold here", energize. Returns the held position."""
        self.prepare()
        drv = GuardedDriver(self.raw, MOTION_CALLS)
        hold = float(read(drv, "getOutputPosition"))
        self.check_abort()  # the position command may itself energize an idle driver
        self._call(drv, "setPositionControl", [hold, self.limits.hold_vel_dps])
        self.check_abort()
        write(drv, "setDeviceToActive", log=self.log)
        start = self.clock()
        active_since = None
        while True:
            self.check_abort()
            sample = actions.read_fast(self.raw)
            if sample["error"]:
                raise Abort(f"driver error {sample['error']} ({sample['error_name']}) on activation")
            if abs(sample["pos_deg"] - hold) > ACTIVATION_JUMP_DEG:
                raise Abort(f"moved {sample['pos_deg'] - hold:+.1f} deg on activation")
            if sample["state"] == STATE_CLOSED_LOOP:
                active_since = self.clock() if active_since is None else active_since
                if self.clock() - active_since >= SETTLE_S:
                    return hold
            elif active_since is not None or self.clock() - start > self.limits.activate_timeout_s:
                raise Abort(f"the driver did not stay in closed loop (state {sample['state']})")
            self.sleep(0.02)

    def _call(self, drv, setter: str, args: list[float]) -> None:
        check_call(setter, args, self.limits)
        write(drv, setter, *args, log=self.log)

    def set_mode_gains(self, mode: str) -> None:
        """Velocity modes get the preset's stiffer integrator, if any; other modes get the original back.

        RAM only. restore_snapshot() puts the original gains back after idle in any case.
        """
        original = read_snapshot(self.snapshot_path)["velocity_gains"]
        integrator = original["vel_integrator_gain"]
        stiff = self.limits.velocity_mode_integrator
        if (MODES[mode].family == "velocity" and stiff is not None
                and same_gain(original["vel_gain"], self.limits.integrator_for_vel_gain)):
            integrator = max(integrator, stiff)
        row = _row("velocity_gains", {**original, "vel_integrator_gain": integrator})
        write(GuardedDriver(self.raw, MOTION_CALLS), row["set"], *row["args"], log=self.log)

    def send(self, mode: str, params: dict, position_deg: float) -> tuple[str, list[str]]:
        setter, args, notes = build_command(mode, params, position_deg, self.limits)
        state = int(read(GuardedDriver(self.raw), "getControllerState"))
        if state != STATE_CLOSED_LOOP:  # a command could power an idle driver up again
            raise Abort(f"not sending: the driver left closed-loop control (state {state})")
        if self.mode_gains:  # only now: a rejected command must change nothing
            self.set_mode_gains(mode)
        self._call(GuardedDriver(self.raw, MOTION_CALLS), setter, args)
        return actions.fmt_call(setter, [round(a, 4) for a in args]), notes
