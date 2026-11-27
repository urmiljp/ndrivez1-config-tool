#!/usr/bin/env python
"""Watched motor + encoder calibration of an NDrive Z1 (firmware 0.3.3). Saves nothing.

Default is a dry run: preflight reads only. With --go it calls runCalibrationSequence()
(or, with --encoder-only, clears error 21 and calls runEncoderCalibration()) and
THE MOTOR TURNS BY ITSELF: pass --go only with the rotor free and power within reach.
saveConfigurations() is not reachable from this tool, so the result stays in RAM.

--max-timeouts N tolerates up to N consecutive read timeouts while calibrating. With the
default 0, any bad status idles the motor.

Run: python config_tool/driver/calibrate_driver.py [--encoder-only] [--max-timeouts N] [--go]
"""
from __future__ import annotations

import argparse
import atexit
import csv
import dataclasses
import datetime as dt
import json
import math
import pathlib
import signal
import sys
import time

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from config_tool.driver.connection import open_driver  # noqa: E402
from config_tool.driver.vendor_tables import READ_ONLY_GETTERS, error_name, status_name  # noqa: E402
from config_tool import profiles  # noqa: E402

EXPECTED_SDK = "0.1.8-beta"
EXPECTED_FW = (0, 3, 3)
MAX_TEMP_C = 60.0
START_TIMEOUT_S = 5.0
TOTAL_TIMEOUT_S = 60.0
IDLE_SETTLE_S = 1.0  # idle must persist this long, in case it pauses between stages
POLL_S = 0.05
STATE_IDLE, STATE_CLOSED_LOOP = 1, 8
STATUS_TIMEOUT = 2
MAX_BLIND_S = 2.0  # even with tolerated timeouts, never go longer than this without a good sample
ERR_CPR_POLEPAIRS_MISMATCH = 21


@dataclasses.dataclass(frozen=True)
class Expect:
    """What the motor profile says the driver should look like before calibrating."""

    motor: tuple[int, int]  # pole pairs, kV
    calib: tuple[float, float]  # volts, amps
    encoder_type: int
    bus_min_v: float  # supply window
    bus_max_v: float

    @classmethod
    def from_profile(cls, profile: profiles.Profile) -> "Expect":
        s = profile.settings
        return cls((s["motor"]["pole_pairs"], s["motor"]["kv"]),
                   (s["calibration"]["voltage_v"], s["calibration"]["current_a"]),
                   s["motor_encoder"]["type"], *profile.supply)


DEFAULT_EXPECT = Expect.from_profile(profiles.load_builtin())
EXPECTED_CALIB = DEFAULT_EXPECT.calib


class Abort(RuntimeError):
    pass


class BadStatus(Abort):
    def __init__(self, name: str, status: int):
        super().__init__(f"{name} returned {status_name(status)}")
        self.status = status


class CalibrationDriver:
    """Getters always; when armed, also setDeviceToIdle and the named extra calls."""

    def __init__(self, drv, armed_calls: tuple[str, ...] = ()):
        self._drv = drv
        self._allowed = ("setDeviceToIdle", *armed_calls) if armed_calls else ()

    def __getattr__(self, name):
        if name not in READ_ONLY_GETTERS and name not in self._allowed:
            raise PermissionError(f"CalibrationDriver: '{name}' is not allowed")
        return getattr(self._drv, name)


def read(drv, name):
    """Call a getter; return its value (or tuple of values); raise on any bad status."""
    r = getattr(drv, name)()
    if int(r[0]) != 0:
        raise BadStatus(name, int(r[0]))
    return r[1] if len(r) == 2 else tuple(r[1:])


def sample(drv) -> dict:
    calibrated, armed = read(drv, "getMotorState")
    i_d, i_q = read(drv, "getIdqCurrents")
    return {
        "state": int(read(drv, "getControllerState")),
        "error": int(read(drv, "getErrorCode")),
        "calibrated": bool(calibrated),
        "armed": bool(armed),
        "encoder_ready": bool(read(drv, "getMotorEncoderState")[1]),
        "bus_v": read(drv, "getBusVoltage"),
        "bus_a": read(drv, "getBusCurrent"),
        "brake_a": read(drv, "getBrakeCurrent"),
        "temp_c": read(drv, "getDriverTemperature"),
        "id_a": i_d,
        "iq_a": i_q,
        "motor_pos_rot": read(drv, "getMotorPosition"),
    }


def check_limits(s: dict, allowed_errors: tuple[int, ...] = (0,), expect: Expect = DEFAULT_EXPECT) -> None:
    if s["error"] not in allowed_errors:
        raise Abort(f"driver error {s['error']} ({error_name(s['error'])})")
    if not expect.bus_min_v <= s["bus_v"] <= expect.bus_max_v:
        raise Abort(f"bus voltage {s['bus_v']:.2f} V outside {expect.bus_min_v}-{expect.bus_max_v} V")
    if s["temp_c"] > MAX_TEMP_C:
        raise Abort(f"driver temperature {s['temp_c']:.1f} C above {MAX_TEMP_C} C")


def preflight(drv, sdk_version: str, encoder_only: bool = False, sleep=time.sleep,
              expect: Expect = DEFAULT_EXPECT) -> dict:
    if sdk_version != EXPECTED_SDK:
        raise Abort(f"SDK {sdk_version} does not match firmware; need {EXPECTED_SDK} (see the README)")
    fw = read(drv, "getFirmwareVersion")
    if tuple(fw) != EXPECTED_FW:
        raise Abort(f"firmware {fw} != {EXPECTED_FW}")
    pole_pairs, kv, current_limit = read(drv, "getMotorParameters")
    if (pole_pairs, kv) != expect.motor:
        raise Abort(f"motor parameters {(pole_pairs, kv)} != {expect.motor}")
    calib = read(drv, "getMotorCalibrationParameters")
    if any(abs(a - b) > 0.01 for a, b in zip(calib, expect.calib)):
        raise Abort(f"calibration volts/amps {calib} != {expect.calib}")
    if current_limit < expect.calib[1]:
        raise Abort(f"current limit {current_limit} A is below the calibration current")
    enc_type = read(drv, "getMotorEncoderConfiguration")[0]
    if enc_type != expect.encoder_type:
        raise Abort(f"motor encoder type {enc_type} != {expect.encoder_type} from the profile")

    bus, brake = [], []
    for _ in range(20):
        s = sample(drv)
        check_limits(s, (0, ERR_CPR_POLEPAIRS_MISMATCH) if encoder_only else (0,), expect)
        bus.append(s["bus_v"])
        brake.append(s["brake_a"])
        sleep(0.1)
    if s["state"] != STATE_IDLE or s["armed"]:
        raise Abort(f"driver is not idle (state {s['state']}, armed {s['armed']})")
    if s["calibrated"] and s["encoder_ready"]:
        raise Abort("driver already reports calibrated with encoder ready; nothing to do")
    if encoder_only and not s["calibrated"]:
        raise Abort("motor is not calibrated; encoder-only calibration needs phase R/L first")
    return {
        "firmware": list(fw), "motor": [pole_pairs, kv, current_limit], "calib_v_a": list(calib),
        "bus_v_min": min(bus), "bus_v_max": max(bus), "brake_a_max": max(brake, key=abs),
        "temp_c": s["temp_c"], "motor_pos_rot": s["motor_pos_rot"], "error": s["error"],
    }


def run_calibration(drv, call: str = "runCalibrationSequence", max_timeouts: int = 0,
                    clock=time.monotonic, sleep=time.sleep, on_sample=lambda s: None,
                    expect: Expect = DEFAULT_EXPECT) -> dict:
    t0 = clock()
    st = getattr(drv, call)()
    if int(st) != 0:
        raise Abort(f"{call} returned {status_name(st)}")
    call_s = clock() - t0
    left_idle = False
    idle_since = None
    states: list[int] = []
    positions: list[float] = []
    timeouts: list[dict] = []
    consecutive = 0
    last_good = call_s
    while True:
        try:
            s = sample(drv)
        except BadStatus as e:
            t = clock() - t0
            consecutive += 1
            if e.status != STATUS_TIMEOUT or consecutive > max_timeouts or t - last_good > MAX_BLIND_S:
                raise Abort(f"{e} at t={t:.2f} s (consecutive failures: {consecutive})") from e
            timeouts.append({"t": t, "what": str(e)})
            sleep(POLL_S)
            continue
        consecutive = 0
        s["t"] = last_good = clock() - t0
        on_sample(s)
        check_limits(s, expect=expect)
        positions.append(s["motor_pos_rot"])
        if not states or states[-1] != s["state"]:
            states.append(s["state"])
        if s["state"] == STATE_CLOSED_LOOP:
            raise Abort("driver entered closed-loop control during calibration")
        if s["state"] != STATE_IDLE:
            left_idle, idle_since = True, None
        elif left_idle:
            idle_since = s["t"] if idle_since is None else idle_since
            if s["t"] - idle_since >= IDLE_SETTLE_S:
                break
        elif s["t"] - call_s > START_TIMEOUT_S:
            if s["calibrated"] and s["encoder_ready"]:  # the call blocked until it had finished
                break
            raise Abort("calibration never started (controller stayed idle)")
        if s["t"] > TOTAL_TIMEOUT_S:
            raise Abort(f"calibration still running after {TOTAL_TIMEOUT_S} s")
        sleep(POLL_S)
    return {"duration_s": s["t"], "call_s": call_s, "states_seen": states, "timeouts": timeouts,
            "pos_min_rot": min(positions), "pos_max_rot": max(positions)}


def verify(drv) -> dict:
    calibrated, armed = read(drv, "getMotorState")
    r, l = read(drv, "getMotorPhaseParameters")
    kp, ki = read(drv, "getCurrentControllerGains")
    encoder = read(drv, "getMotorEncoderState")
    error = int(read(drv, "getErrorCode"))
    checks = {
        "calibrated": bool(calibrated),
        "idle": not armed,
        "no_error": error == 0,
        "encoder_ready": bool(encoder[1]),
        "resistance_plausible": 0.02 < r < 1.5,
        "inductance_plausible": math.isfinite(l) and 2e-6 <= l <= 4e-3,
        "current_gains_finite": math.isfinite(kp) and math.isfinite(ki),
    }
    return {"phase_r_ohm": r, "phase_l_h": l, "current_gains": [kp, ki], "encoder_state": list(encoder),
            "error": error, "debug_error": read(drv, "getDebugErrorCode"), "checks": checks,
            "passed": all(checks.values())}


def execute(raw_drv, sdk_version: str, go: bool, encoder_only: bool = False, max_timeouts: int = 0,
            clock=time.monotonic, sleep=time.sleep, log=print, on_sample=lambda s: None,
            expect: Expect = DEFAULT_EXPECT) -> dict:
    call = "runEncoderCalibration" if encoder_only else "runCalibrationSequence"
    extra = (call, "clearDriverErrors") if encoder_only else (call,)
    drv = CalibrationDriver(raw_drv, extra if go else ())
    report: dict = {"go": go, "call": call, "max_timeouts": max_timeouts}
    done = False

    def idle_once():
        nonlocal done
        if done or not go:
            return
        for _ in range(3):
            try:
                st = drv.setDeviceToIdle()
            except Exception as e:  # noqa: BLE001 - keep trying to reach idle
                log(f"setDeviceToIdle raised {e!r}")
                continue
            if int(st) == 0:
                done = True
                return
            log(f"setDeviceToIdle returned {status_name(st)}")
        log("COULD NOT CONFIRM IDLE: DISCONNECT THE BATTERY")

    try:
        report["preflight"] = preflight(drv, sdk_version, encoder_only, sleep, expect)
        log(f"preflight OK: {report['preflight']}")
        if not go:
            clear = "clearDriverErrors() if error 21 is set, then " if encoder_only else ""
            log(f"dry run. With --go this calls: {clear}{call}() once, polls getters, "
                "then setDeviceToIdle(). Nothing is saved.")
            return report
        atexit.register(idle_once)
        try:
            if report["preflight"]["error"] != 0:
                st = drv.clearDriverErrors()
                if int(st) != 0:
                    raise Abort(f"clearDriverErrors returned {status_name(st)}")
                sleep(0.5)
                if int(read(drv, "getErrorCode")) != 0:
                    raise Abort("error did not clear")
            report["run"] = run_calibration(drv, call, max_timeouts, clock, sleep, on_sample, expect)
            log(f"run finished: {report['run']}")
        finally:
            idle_once()
        report["result"] = verify(drv)
        log(f"result: {report['result']}")
    except (Abort, KeyboardInterrupt) as e:
        report["aborted"] = str(e) or type(e).__name__
        log(f"ABORTED: {report['aborted']}")
        try:
            report["debug_error"] = read(drv, "getDebugErrorCode")
            report["error"] = read(drv, "getErrorCode")
            log(f"error {report['error']}, debug {report['debug_error']}")
        except Exception as e2:  # noqa: BLE001 - diagnostics only
            log(f"could not read error codes: {e2!r}")
    finally:
        idle_once()
        # The handler holds the driver. A driver still referenced at interpreter exit,
        # after the interface is closed, segfaults the vendor library (reproduced).
        atexit.unregister(idle_once)
    return report


def _interrupt(signum, _frame):
    raise KeyboardInterrupt(f"signal {signum}")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--go", action="store_true", help="actually calibrate (the motor turns)")
    ap.add_argument("--encoder-only", action="store_true", help="motor R/L already measured")
    ap.add_argument("--max-timeouts", type=int, default=0, choices=range(0, 6))
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--node", type=int, default=None)
    ap.add_argument("--profile", default=profiles.DEFAULT_ID, help="motor profile id")
    a = ap.parse_args()
    expect = Expect.from_profile(profiles.load_all()[0][a.profile])

    import nmotion_transport as nt
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, _interrupt)

    out = ROOT / "logs" / dt.datetime.now().strftime("%Y%m%d-%H%M%S-calibration")
    out.mkdir(parents=True)
    with open_driver("usb", a.port, a.node) as (drv, _iface, _node), \
            (out / "samples.csv").open("w", newline="") as f:
        writer = None

        def on_sample(s):
            nonlocal writer
            if writer is None:
                writer = csv.DictWriter(f, fieldnames=list(s))
                writer.writeheader()
            writer.writerow(s)
            f.flush()

        report = execute(drv, nt.getCurrentLibraryVersion(), a.go, a.encoder_only, a.max_timeouts,
                         on_sample=on_sample, expect=expect)
    (out / "report.json").write_text(json.dumps(report, indent=2, default=str))
    print(f"log: {out}")
    if "aborted" in report:
        return 1
    return 0 if not a.go or report["result"]["passed"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
