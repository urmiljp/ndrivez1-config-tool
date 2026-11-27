#!/usr/bin/env python
"""Is the temporary current limit RAM-only, and does the driver tolerate it? THE MOTOR ENERGIZES.

Run: python config_tool/probes/probe_torque_cap.py --go
     then disconnect and reconnect the battery, and run it again with --verify
"""
import math
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2]))

from config_tool import actions, motion  # noqa: E402
from config_tool.driver.calibrate_driver import Abort  # noqa: E402
from config_tool.probes.probe_common import Probe, run_probe  # noqa: E402

PLAN = """Probe: temporary current limit. Needs a calibrated driver whose settings are saved.
  Stage 1 (--go): activate with the temporary limit, hold 3 s, record currents and errors and whether
  the calibration survived, setDeviceToIdle(). The limit is deliberately NOT restored.
  Then power-cycle the driver.
  Stage 2 (--verify, read-only): the current limit must be back to the original, proving it was
  never saved. Nothing is saved by either stage."""


def _close(a: float, b: float) -> bool:
    return math.isclose(a, b, rel_tol=1e-3, abs_tol=1e-3)


def stage1(probe: Probe) -> dict:
    original = probe.motor()["current_limit_a"]
    probe.confirm(f"HANDS OFF. The motor will energize and hold. Present current limit: {original:g} A.")
    result = {"original_a": original}
    try:
        _hold, cap = probe.activate()
        result["cap_a"] = cap
        samples = probe.watch(3.0)
        result.update(
            max_abs_iq_a=max(abs(s["iq_a"]) for s in samples), max_abs_id_a=max(abs(s["id_a"]) for s in samples),
            max_abs_phase_a=max(abs(x) for s in samples for x in s["phase_a"]))
        if not probe.idle():
            raise Abort("could not idle")
        state = actions.read_slow(probe.drv)
        result.update(calibration_survived=state["calibrated"] and state["encoder_ready"])
    except Abort as e:
        probe.stop()
        return {**result, "passed": False, "aborted": str(e)}
    if _close(cap, original):
        probe.stop()
        return {**result, "passed": False, "aborted": "the limit is already at the cap; nothing can be proven"}
    probe.log(f"The driver is idle with the limit still at {cap:g} A. Disconnect the battery, reconnect it, "
              "then run this again with --verify.")
    return {**result, "passed": None, "waiting_for": "power cycle and --verify"}


def stage2(probe: Probe) -> dict:
    first = probe.previous
    if first.get("passed") is not None or "cap_a" not in first:
        raise Abort("run stage 1 (--go) successfully first")
    if probe.ask("Have you power-cycled the driver since stage 1? (yes/no) ").strip().lower() != "yes":
        raise Abort("not confirmed")
    now = probe.motor()["current_limit_a"]
    state = actions.read_slow(probe.drv)
    reverted = _close(now, first["original_a"])
    if probe.snapshot_path.exists():
        current, _ = actions.read_settings(probe.drv)
        if motion.snapshot_already_restored(probe.snapshot_path, current):
            probe.snapshot_path.unlink()
    return {**first, "waiting_for": None, "after_power_cycle_a": now, "persisted": not reverted,
            "calibrated_after_power_cycle": state["calibrated"],
            "passed": bool(reverted and first["calibration_survived"])}


def body(probe: Probe, args) -> dict:
    return stage2(probe) if args.verify else stage1(probe)


if __name__ == "__main__":
    raise SystemExit(run_probe("torque_cap", PLAN, body,
                               extra_args=[("--verify", "stage 2, after a power cycle")]))
