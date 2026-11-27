"""Driver operations of the config tool: reading, planning and running writes.

Every function takes the raw SDK driver and wraps it in an allowlisting guard that
permits only the calls that operation needs. The apply, save and calibration sequences are the
ones the CLI tools use (config_tool/driver/setup_driver.py, config_tool/driver/calibrate_driver.py).
"""
from __future__ import annotations

import time

from config_tool.driver.vendor_tables import (CONTROLLER_MODE_NAMES, CONTROLLER_STATE_NAMES, error_name,
                                              status_name)
from config_tool import profiles
from config_tool.registry import BY_KEY, GROUPS, cross_check
from config_tool.driver.calibrate_driver import EXPECTED_FW, EXPECTED_SDK, Abort, Expect, execute, read
from config_tool.driver.setup_driver import GuardedDriver, apply_settings, compare, preflight, save_and_reboot, values

SUPPORTED_FW = ".".join(map(str, EXPECTED_FW))
SUPPORTED_SDK = EXPECTED_SDK
# Driver settings that must match the profile before calibrating (gains do not matter).
CALIBRATION_GROUPS = ("motor", "calibration", "motor_encoder", "gearbox", "dc_bus", "regen",
                      "brake_resistor", "startup")


def available_groups(raw) -> list:
    """Registry groups this SDK version can both read and write."""
    return [g for g in GROUPS if hasattr(raw, g.getter) and all(hasattr(raw, s) for s in g.setters())]


def read_info(raw) -> dict:
    drv = GuardedDriver(raw)
    return {
        "firmware": ".".join(map(str, read(drv, "getFirmwareVersion"))),
        "hardware": ".".join(map(str, read(drv, "getHardwareVersion"))),
        "commit": str(read(drv, "getFirmwareCommit")),
        "node": int(read(drv, "getNodeId")),
    }


def read_settings(raw) -> tuple[dict, dict]:
    drv = GuardedDriver(raw)
    settings, errors = {}, {}
    for g in available_groups(raw):
        try:
            settings[g.key] = g.decode(values(drv, g.getter))
        except Exception as e:  # noqa: BLE001 - one unreadable setting must not hide the rest
            errors[g.key] = str(e)
    return settings, errors


def read_fast(raw) -> dict:
    """Values needed every cycle."""
    drv = GuardedDriver(raw)
    state = int(read(drv, "getControllerState"))
    error = int(read(drv, "getErrorCode"))
    return {
        "state": state,
        "state_name": CONTROLLER_STATE_NAMES.get(state, f"STATE_{state}"),
        "error": error,
        "error_name": error_name(error),
        "pos_deg": float(read(drv, "getOutputPosition")),
        "vel_dps": float(read(drv, "getOutputVelocity")),
        "torque_nm": float(read(drv, "getOutputTorque")),
        "enc_raw": int(read(drv, "getMotorEncoderRawData")),
    }


def read_slow(raw) -> dict:
    drv = GuardedDriver(raw)
    mode = int(read(drv, "getControllerMode"))
    calibrated, armed = read(drv, "getMotorState")
    i_d, i_q = read(drv, "getIdqCurrents")
    phase = read(drv, "getMotorPhaseCurrents")
    return {
        "mode": mode,
        "mode_name": CONTROLLER_MODE_NAMES.get(mode, f"MODE_{mode}"),
        "calibrated": bool(calibrated),
        "armed": bool(armed),
        "encoder_ready": bool(read(drv, "getMotorEncoderState")[1]),
        "bus_v": float(read(drv, "getBusVoltage")),
        "bus_a": float(read(drv, "getBusCurrent")),
        "brake_a": float(read(drv, "getBrakeCurrent")),
        "temp_c": float(read(drv, "getDriverTemperature")),
        "id_a": float(i_d),
        "iq_a": float(i_q),
        "phase_a": [float(x) for x in (phase if isinstance(phase, (tuple, list)) else [phase])],
        "motor_pos_rot": float(read(drv, "getMotorPosition")),
    }


def fmt_call(name: str, args=()) -> str:
    return f"{name}({', '.join(repr(a) for a in args)})"


def apply_rows(current: dict, wanted: dict) -> tuple[list[dict], list[str]]:
    """Rows for the groups in `wanted` that differ from the driver, plus validation errors."""
    wanted, errors = profiles.validate_values(wanted)
    errors += cross_check({**current, **wanted})
    if errors:
        return [], errors
    rows = []
    for key in profiles.diff(wanted, current):
        g = BY_KEY[key]
        setter, args = g.call(wanted[key])
        rows.append({"group": key, "set": setter, "args": args, "get": g.getter, "expect": g.expect(wanted[key]),
                     "abs_tol": g.abs_tol, "needs_calibration": g.needs_calibration})
    return rows, []


def run_apply(raw, sdk_version: str, rows: list[dict], expect: Expect, log) -> None:
    drv = GuardedDriver(raw, tuple(r["set"] for r in rows))
    preflight(drv, sdk_version, expect)
    apply_settings(drv, rows, log)
    # A later setter may disturb an earlier setting, so check them all again.
    bad = [r for r in compare(drv, {"settings": rows}) if not r["ok"]]
    if bad:
        raise Abort(f"settings changed after being applied: {[r['set'] for r in bad]}; nothing saved")


def run_save(raw, sdk_version: str, expect: Expect, sleep=time.sleep, log=print) -> None:
    preflight(GuardedDriver(raw), sdk_version, expect)
    save_and_reboot(GuardedDriver(raw, ("saveConfigurations", "rebootDriver")), sleep, log)


def run_set_node_id(raw, sdk_version: str, node_id: int, expect: Expect, log) -> None:
    """Send the new node ID (RAM only).

    The driver reconnects to take it, so the reply's status proves nothing either way: the caller
    must reconnect with the new ID and read it back.
    """
    preflight(GuardedDriver(raw), sdk_version, expect)
    status = int(GuardedDriver(raw, ("setNodeId",)).setNodeId(node_id))
    log(f"setNodeId({node_id}) -> {status_name(status)}")


def calibration_mismatches(current: dict, profile: profiles.Profile) -> list[str]:
    wanted = {k: v for k, v in profile.settings.items() if k in CALIBRATION_GROUPS}
    return profiles.diff(wanted, current)


def run_calibration(raw, sdk_version: str, expect: Expect, clock, sleep, log, on_sample) -> dict:
    """The watched calibration of config_tool/driver/calibrate_driver.py. Saves nothing."""
    report = execute(raw, sdk_version, True, False, 0, clock=clock, sleep=sleep, log=log,
                     on_sample=on_sample, expect=expect)
    if "aborted" in report:
        raise Abort(report["aborted"])
    if not report["result"]["passed"]:
        failed = [k for k, ok in report["result"]["checks"].items() if not ok]
        raise Abort(f"calibration did not pass: {failed}, error {report['result']['error']}")
    return report
