#!/usr/bin/env python
"""What does the driver do when the PC stops talking to it? THE MOTOR ENERGIZES AND CAN SPIN.

Run: python config_tool/probes/probe_comms_loss.py --go
"""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2]))

from config_tool import actions  # noqa: E402
from config_tool.driver.calibrate_driver import Abort, read  # noqa: E402
from config_tool.probes.probe_common import Probe, run_probe  # noqa: E402

QUIET_S = 2.0
TORQUE_NM, TORQUE_SPEED_DPS = 0.02, 60.0
TORQUE_WATCH_S, SPEED_ABORT_DPS = 1.5, 120.0  # watched before going silent in torque mode
PLAN = f"""Probe: loss of communication. Needs a calibrated driver. NOTHING MAY TOUCH THE ROTOR.
For each of two cases ((a) {QUIET_S:g} s without any call, (b) interface closed for {QUIET_S:g} s and reopened):
  - activate (temporary current limit), hold position, go silent, read state;
  - setTorqueControl({TORQUE_NM}, {TORQUE_SPEED_DPS:g}), watch {TORQUE_WATCH_S:g} s, go silent, read state, velocity and torque.
It goes silent only if the speed stayed below {SPEED_ABORT_DPS:g} deg/s while watched. During the silence
nothing watches the rotor. Keep clear and be ready to disconnect power. Idle and restore afterwards."""


def _after_silence(probe: Probe) -> dict:
    sample = actions.read_fast(probe.drv)
    connected, heartbeat = read(probe.guard(), "getCANCommunicationStatus")
    return {"state": sample["state"], "error": sample["error"], "vel_dps": sample["vel_dps"],
            "torque_nm": sample["torque_nm"], "can_connected": bool(connected), "can_heartbeat": bool(heartbeat),
            "still_active": sample["state"] == 8}


def _silence(probe: Probe, close: bool) -> dict:
    if close:
        probe.close()
    probe.sleep(QUIET_S)
    if close:
        probe.open()
    return _after_silence(probe)


def _case(probe: Probe, close: bool) -> dict:
    probe.confirm(f"HANDS OFF. Case: {'interface closed' if close else 'no calls'}. The motor will energize.")
    probe.activate()
    probe.watch(0.5)
    case = {"position": _silence(probe, close)}
    if case["position"]["still_active"] and not case["position"]["error"]:
        probe.send("torque", {"torque": TORQUE_NM, "speed": TORQUE_SPEED_DPS})
        watched = probe.watch(TORQUE_WATCH_S, max_speed_dps=SPEED_ABORT_DPS)
        case["torque_watched_peak_dps"] = max(abs(s["vel_dps"]) for s in watched)
        case["torque"] = _silence(probe, close)
    probe.stop()
    return case


def body(probe: Probe, _args) -> dict:
    if actions.read_fast(probe.drv)["state"] != 1:
        raise Abort("the driver is not idle")
    result = {"quiet": _case(probe, False), "closed": _case(probe, True)}
    persisted = [case[part]["still_active"] for case in (result["quiet"], result["closed"])
                 for part in ("position", "torque") if part in case]
    return {"passed": True, "commands_persist": any(persisted), **result}


if __name__ == "__main__":
    raise SystemExit(run_probe("comms_loss", PLAN, body))
