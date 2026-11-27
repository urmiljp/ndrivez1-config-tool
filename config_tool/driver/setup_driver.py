#!/usr/bin/env python
"""Fresh setup of an NDrive Z1 from a motor profile. WRITES EEPROM AND REBOOTS.

Stages, run in order, one process each. Without --go a stage only reads.
  erase      eraseConfigurations(), rebootDriver()
  configure  apply settings, check read-back, saveConfigurations(), rebootDriver()
  calibrate  watched runCalibrationSequence() (THE MOTOR TURNS); only if every check
             passes: saveConfigurations(), rebootDriver()
  verify     read-only: compare the driver with the profile and report calibration

Pass --go only when you want exactly the writes the stage lists above.
Run: python config_tool/driver/setup_driver.py STAGE [--go]
"""
from __future__ import annotations

import argparse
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
from config_tool.driver.vendor_tables import READ_ONLY_GETTERS, status_name  # noqa: E402
from config_tool import profiles  # noqa: E402
from config_tool.driver.calibrate_driver import (  # noqa: E402
    DEFAULT_EXPECT, EXPECTED_FW, EXPECTED_SDK, STATE_IDLE, STATUS_TIMEOUT, Abort, Expect, check_limits,
    execute, read, sample,
)

WRITE_WAIT_S = 3.0  # let an EEPROM write finish before asking for a reboot
STAGES = ("erase", "configure", "calibrate", "verify")


def config_from_profile(profile: profiles.Profile) -> dict:
    return {"settings": profiles.to_settings(profile), "expect": Expect.from_profile(profile)}


def load_config(profile_id: str = profiles.DEFAULT_ID) -> dict:
    found, problems = profiles.load_all()
    if profile_id not in found:
        raise Abort(f"no valid profile '{profile_id}' (have {sorted(found)}; skipped {problems})")
    return config_from_profile(found[profile_id])


class GuardedDriver:
    """Getters, plus exactly the calls a stage has been armed with."""

    def __init__(self, drv, allowed: tuple[str, ...] = ()):
        self._drv = drv
        self._allowed = allowed

    def __getattr__(self, name):
        if name not in READ_ONLY_GETTERS and name not in self._allowed:
            raise PermissionError(f"GuardedDriver: '{name}' is not allowed")
        return getattr(self._drv, name)


def values(drv, getter: str) -> list:
    v = read(drv, getter)
    return list(v) if isinstance(v, tuple) else [v]


def matches(setting: dict, actual: list) -> bool:
    abs_tol = setting.get("abs_tol", 1e-4)
    if len(actual) < len(setting["expect"]):
        return False
    for want, got in zip(setting["expect"], actual):
        if isinstance(want, bool) or isinstance(got, bool):
            if bool(want) != bool(got):
                return False
        elif not math.isclose(want, got, rel_tol=1e-3, abs_tol=abs_tol):
            return False
    return True


def compare(drv, config: dict) -> list[dict]:
    rows = []
    for s in config["settings"]:
        actual = values(drv, s["get"])
        rows.append({"set": s["set"], "target": s["expect"], "actual": actual, "ok": matches(s, actual)})
    return rows


def preflight(drv, sdk_version: str, expect: Expect = DEFAULT_EXPECT) -> dict:
    if sdk_version != EXPECTED_SDK:
        raise Abort(f"SDK {sdk_version} does not match firmware; need {EXPECTED_SDK} (see the README)")
    fw = read(drv, "getFirmwareVersion")
    if tuple(fw) != EXPECTED_FW:
        raise Abort(f"firmware {fw} != {EXPECTED_FW}")
    s = sample(drv)
    check_limits(s, (s["error"],), expect)  # voltage and temperature; a stale error code is allowed here
    if s["state"] != STATE_IDLE or s["armed"]:
        raise Abort(f"driver is not idle (state {s['state']}, armed {s['armed']})")
    return s


def write(drv, call: str, *args, tolerate_timeout: bool = False, log=print) -> None:
    st = int(getattr(drv, call)(*args))
    log(f"{call}{args} -> {status_name(st)}")
    if st != 0 and not (tolerate_timeout and st == STATUS_TIMEOUT):
        raise Abort(f"{call} returned {status_name(st)}")


def save_and_reboot(drv, sleep=time.sleep, log=print) -> None:
    # The driver may reboot before replying; `verify` is what proves the result.
    write(drv, "saveConfigurations", tolerate_timeout=True, log=log)
    sleep(WRITE_WAIT_S)
    log(f"rebootDriver() -> {status_name(drv.rebootDriver())}")


def apply_settings(drv, rows: list[dict], log=print) -> None:
    """Write each setting to RAM and check its read-back; stop at the first problem."""
    for s in rows:
        write(drv, s["set"], *s["args"], log=log)
        actual = values(drv, s["get"])
        if not matches(s, actual):
            raise Abort(f"{s['set']}: read back {actual}, expected {s['expect']}; nothing saved")


def erase(raw, sdk_version: str, go: bool, sleep=time.sleep, log=print,
          expect: Expect = DEFAULT_EXPECT) -> dict:
    drv = GuardedDriver(raw, ("eraseConfigurations", "rebootDriver") if go else ())
    report = {"preflight": preflight(drv, sdk_version, expect)}
    if not go:
        log("dry run. With --go: eraseConfigurations(), wait, rebootDriver().")
        return report
    write(drv, "eraseConfigurations", tolerate_timeout=True, log=log)
    sleep(WRITE_WAIT_S)
    log(f"rebootDriver() -> {status_name(drv.rebootDriver())}")
    return report


def configure(raw, sdk_version: str, config: dict, go: bool, sleep=time.sleep, log=print) -> dict:
    setters = tuple(s["set"] for s in config["settings"])
    drv = GuardedDriver(raw, (*setters, "saveConfigurations", "rebootDriver") if go else ())
    expect = config.get("expect", DEFAULT_EXPECT)
    report = {"preflight": preflight(drv, sdk_version, expect), "before": compare(drv, config)}
    for r in report["before"]:
        log(f"{r['set']:32s} now {r['actual']}  target {r['target']}  {'ok' if r['ok'] else 'differs'}")
    if not go:
        log("dry run. With --go: apply each setting, check read-back, saveConfigurations(), rebootDriver().")
        return report
    apply_settings(drv, config["settings"], log)
    report["after"] = compare(drv, config)
    bad = [r for r in report["after"] if not r["ok"]]
    if bad:
        raise Abort(f"settings changed after being applied: {bad}; nothing saved")
    save_and_reboot(drv, sleep, log)
    return report


def calibrate(raw, sdk_version: str, config: dict, go: bool, max_timeouts: int = 0,
              clock=time.monotonic, sleep=time.sleep, log=print, on_sample=lambda s: None) -> dict:
    reader = GuardedDriver(raw)
    bad = [r for r in compare(reader, config) if not r["ok"]]
    if bad:
        raise Abort(f"driver does not match the motor profile; run configure first: {bad}")
    report = execute(raw, sdk_version, go, False, max_timeouts, clock=clock, sleep=sleep, log=log,
                     on_sample=on_sample, expect=config.get("expect", DEFAULT_EXPECT))
    if not go:
        return report
    if "aborted" in report or not report["result"]["passed"]:
        raise Abort(f"calibration did not pass; nothing saved: {report.get('aborted') or report['result']}")
    save_and_reboot(GuardedDriver(raw, ("saveConfigurations", "rebootDriver")), sleep, log)
    report["saved"] = True
    return report


def verify(raw, config: dict, log=print) -> dict:
    drv = GuardedDriver(raw)
    rows = compare(drv, config)
    for r in rows:
        log(f"{r['set']:32s} {r['actual']}  {'ok' if r['ok'] else 'DIFFERS from ' + str(r['target'])}")
    state = {n: values(drv, n) for n in (
        "getMotorState", "getMotorEncoderState", "getMotorPhaseParameters", "getCurrentControllerGains",
        "getErrorCode", "getDebugErrorCode", "getControllerState", "getNodeId", "getBusVoltage",
        "getCurrentFilter", "getEncoderDataFilter", "getMotorEncoderBandwidth")}
    for k, v in state.items():
        log(f"{k:32s} {v}")
    return {"settings": rows, "settings_ok": all(r["ok"] for r in rows), "state": state}


def _interrupt(signum, _frame):
    raise KeyboardInterrupt(f"signal {signum}")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("stage", choices=STAGES)
    ap.add_argument("--go", action="store_true", help="perform the writes")
    ap.add_argument("--max-timeouts", type=int, default=0, choices=range(0, 6), help="calibrate only")
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--node", type=int, default=None)
    ap.add_argument("--profile", default=profiles.DEFAULT_ID, help="motor profile id")
    a = ap.parse_args()

    import nmotion_transport as nt
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, _interrupt)
    config = load_config(a.profile)
    out = ROOT / "logs" / dt.datetime.now().strftime(f"%Y%m%d-%H%M%S-setup-{a.stage}")
    out.mkdir(parents=True)
    samples: list[dict] = []
    code = 0
    report: dict = {}
    try:
        with open_driver("usb", a.port, a.node) as (drv, _iface, _node):
            try:
                sdk = nt.getCurrentLibraryVersion()
                if a.stage == "erase":
                    report = erase(drv, sdk, a.go, expect=config["expect"])
                elif a.stage == "configure":
                    report = configure(drv, sdk, config, a.go)
                elif a.stage == "calibrate":
                    report = calibrate(drv, sdk, config, a.go, a.max_timeouts, on_sample=samples.append)
                else:
                    report = verify(drv, config)
                    code = 0 if report["settings_ok"] else 2
            finally:
                del drv
    except (Abort, KeyboardInterrupt) as e:
        report = {"aborted": str(e) or type(e).__name__}
        print(f"ABORTED: {report['aborted']}")
        code = 1
    (out / "report.json").write_text(json.dumps(report, indent=2, default=str))
    if samples:
        (out / "samples.json").write_text(json.dumps(samples, default=str))
    print(f"log: {out}")
    return code


if __name__ == "__main__":
    raise SystemExit(main())
