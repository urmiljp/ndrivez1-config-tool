#!/usr/bin/env python
"""Does a position command energize an idle driver, and does activating jump to an old setpoint?
THE MOTOR ENERGIZES.

Run: python config_tool/probes/probe_activation.py --go
"""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2]))

from config_tool import actions, motion  # noqa: E402
from config_tool.driver.calibrate_driver import STATE_IDLE, Abort  # noqa: E402
from config_tool.probes.probe_common import Probe, run_probe  # noqa: E402

PASS_JUMP_DEG = 5.0
SETPOINT_WATCH_S = 0.5
PLAN = """Probe: activation. Needs a calibrated driver; the rotor must be free to turn.
  1. (after go, HANDS OFF) temporary current limit, then "hold here" with
     setPositionControl while IDLE. THE MOTOR MAY ENERGIZE. Watched for 0.5 s, then
     setDeviceToIdle() and restore the limits.
  2. With the driver confirmed idle, you turn the rotor 20-60 degrees by hand and let go.
  3. (after go, HANDS OFF) temporary limits, setPositionControl(<new position>),
     setDeviceToActive(). THE MOTOR ENERGIZES. Watched for 2 s.
  4. setDeviceToIdle(), restore the limits.
Passes if the motor moves at most 5 degrees in step 3. Nothing is saved."""


def command_while_idle(probe: Probe) -> tuple[float, dict]:
    """Send "hold here" to the idle driver and record whether that alone energized it."""
    drv = probe.guard("setPositionControl")
    old = actions.read_fast(probe.drv)["pos_deg"]
    status = int(drv.setPositionControl(old, probe.limits.hold_vel_dps))
    if status != 0:
        raise Abort(f"setPositionControl while idle returned status {status}")
    end, moved = probe.clock() + SETPOINT_WATCH_S, 0.0
    while True:
        s = {**actions.read_fast(probe.drv), **actions.read_slow(probe.drv)}
        moved = max(moved, abs(s["pos_deg"] - old))
        if s["error"]:
            raise Abort(f"driver error {s['error']} ({s['error_name']}) after the idle setpoint")
        if moved > motion.ACTIVATION_JUMP_DEG:
            raise Abort(f"moved {moved:.1f} deg after the idle setpoint")
        energized = s["state"] != STATE_IDLE or s["armed"]
        if energized or probe.clock() >= end:  # stop at the first sign of power
            break
        probe.sleep(0.02)
    return old, {"setpoint_energized": energized, "state_after_idle_setpoint": s["state"],
                 "armed_after_idle_setpoint": s["armed"], "mode_after_idle_setpoint": s["mode"],
                 "max_move_on_setpoint_deg": moved}


def body(probe: Probe, _args) -> dict:
    if actions.read_fast(probe.drv)["state"] != STATE_IDLE:
        raise Abort("the driver is not idle")
    probe.confirm("HANDS OFF. The motor MAY ENERGIZE now, with the temporary current limit.")
    probe.prepare()
    old, result = command_while_idle(probe)
    probe.stop()
    probe.log(f"After the idle setpoint: {result}")
    try:
        probe.ask("The driver is idle. Turn the rotor by hand 20 to 60 degrees, take your hand away, "
                  "then press Enter. ")
        now = actions.read_fast(probe.drv)
        if now["state"] != STATE_IDLE:
            probe.energized = True
            raise Abort(f"the driver left idle while the rotor was being turned (state {now['state']})")
        offset = now["pos_deg"] - old
        result["old_setpoint_offset_deg"] = offset
        if not 15.0 <= abs(offset) <= 90.0:
            raise Abort(f"the rotor is {offset:+.1f} deg from the old setpoint; need 15 to 90 deg")
        probe.confirm("HANDS OFF. The motor will energize and should stay where it is.")
        hold, cap = probe.activate()
        samples = probe.watch(2.0)
        jump = max(abs(s["pos_deg"] - hold) for s in samples)
        result.update(passed=jump <= PASS_JUMP_DEG, max_jump_deg=jump, cap_a=cap)
    except Abort as e:
        result.update(passed=False, aborted=str(e))
    if probe.energized:
        probe.stop()
    return result


if __name__ == "__main__":
    raise SystemExit(run_probe("activation", PLAN, body))
