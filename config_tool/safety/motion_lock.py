"""What the probes measured about the driver, and which motion modes that unlocks.

The record is written by config_tool/probes/probe_*.py. Only results measured on hardware, with the
firmware that is connected now, unlock anything.
"""
from __future__ import annotations

import json
import pathlib

RECORD_PATH = pathlib.Path(__file__).resolve().parents[2] / "docs" / "driver_behaviour.json"
PROBES = ("activation", "comms_loss", "torque_cap")


def load(path: pathlib.Path = RECORD_PATH) -> dict:
    try:
        data = json.loads(pathlib.Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def gate(record: dict, firmware: str) -> tuple[set[str], list[str]]:
    """(motion families allowed on hardware, reasons for whatever is locked)."""
    if record and (record.get("source") != "hardware" or record.get("firmware") != firmware):
        return set(), [f"the probe record is not from this driver firmware ({firmware})"]
    probes = record.get("probes", {})
    missing = [name for name in PROBES if probes.get(name, {}).get("passed") is not True]
    if missing:
        return set(), [f"probe not passed yet: config_tool/probes/probe_{name}.py" for name in missing]
    # Only an explicit "does not persist" or a recorded review unlocks open-ended commands.
    if probes["comms_loss"].get("commands_persist") is False or record.get("persistence_reviewed") is True:
        return {"position", "velocity", "torque"}, []
    return {"position"}, ["torque and velocity are locked: commands persist when the PC stops talking; "
                          "review docs/driver_behaviour.md first"]
