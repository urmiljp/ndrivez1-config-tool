"""A stand-in for the 0.1.8 SDK Driver, for the tests only. No hardware, no SDK.

It mimics call signatures and return shapes, not physics. How the real driver behaves
on activation, on lost communication or under a low current limit is unknown until the
probes in config_tool/probes/ have measured it, so nothing here is evidence about the hardware.
"""
from __future__ import annotations

import copy
import json
import math
import os
import time
from contextlib import contextmanager

from config_tool import profiles
from config_tool.registry import GROUPS
from config_tool.safety import motion_lock

FAKE_SDK = "0.1.8-beta"
# A probe record that unlocks every motion mode, for tests that are not about the gate.
PASSED_PROBES = {"source": "hardware", "firmware": "0.3.3",
                 "probes": {name: {"passed": True, "commands_persist": False} for name in motion_lock.PROBES}}
IDLE, ENCODER_CAL, MOTOR_CAL, CLOSED_LOOP = 1, 7, 4, 8
TORQUE, VELOCITY, POSITION = 1, 2, 3
MOTOR_CAL_S, ENCODER_CAL_S = 1.5, 2.0

# Factory values seen after eraseConfigurations() on 2026-11-26; others are placeholders.
FACTORY = {
    "motor": [20, 100, 24.0], "calibration": [2.0, 10.0], "motor_encoder": [0, 4096, True], "gearbox": [1.0],
    "dc_bus": [8.0, 59.92], "regen": [5.0], "brake_resistor": [False, 0.0],
    "current_bandwidth": [1000.0], "position_gain": [60.0], "velocity_gains": [0.075, 0.333],
    "current_filter": [1.0], "encoder_filter": [0.5], "encoder_bandwidth": [1000.0],
    "startup": [False, False, False],
}


def _configured() -> dict:
    ram = copy.deepcopy(FACTORY)
    builtin = profiles.load_builtin()
    for row in profiles.to_settings(builtin):
        ram[row["group"]] = list(row["expect"])
    return ram


class FakeDriver:
    def __init__(self, configured: bool = True, calibrated: bool = False, clock=time.monotonic,
                 log_path: str | None = None):
        self.clock = clock
        self.log_path = log_path
        self.eeprom = _configured() if configured else copy.deepcopy(FACTORY)
        self.eeprom_calibrated = calibrated
        self.eeprom_node = 0
        self.calls: list[tuple] = []  # every non-getter call, in order
        self.fail: dict[str, int] = {}  # method name -> status code to return
        self.bus_v = 16.3
        self.temp_c = 31.0
        self.pos_deg = 106.7
        self.vel_dps = 0.0
        self.calibration_error = 0  # set to 21 to make calibration fail
        self.torque_override: float | None = None
        self.vel_override: float | None = None
        self._boot()

    def _boot(self) -> None:
        self.ram = copy.deepcopy(self.eeprom)
        self.node = self.eeprom_node
        self.calibrated = self.encoder_ready = self.eeprom_calibrated
        self.state, self.mode, self.error = IDLE, POSITION, 0
        self.target = {"pos": self.pos_deg, "vel": 0.0, "limit": 0.0, "torque": 0.0, "ramp": 0.0}
        self.vel_dps = 0.0
        self._cal_start = None
        self._t = self.clock()

    # -- helpers -----------------------------------------------------------------
    def _write(self, name: str, *args) -> int:
        self._advance()
        self.calls.append((name, *args))
        if self.log_path:
            with open(self.log_path, "a", encoding="utf-8") as f:
                f.write(json.dumps({"pid": os.getpid(), "call": name, "args": args}) + "\n")
        return self.fail.get(name, 0)

    def _read(self, name: str, *values) -> tuple:
        status = self.fail.get(name, 0)
        return (status, *values)

    def _advance(self) -> None:
        now = self.clock()
        dt, self._t = max(0.0, now - self._t), now
        if self._cal_start is not None:
            t = now - self._cal_start
            if t < MOTOR_CAL_S:
                self.state = MOTOR_CAL
            elif t < MOTOR_CAL_S + ENCODER_CAL_S:
                self.state, self.calibrated = ENCODER_CAL, True
                self.pos_deg += 90.0 * dt
            else:
                self.state, self._cal_start = IDLE, None
                self.calibrated = True
                self.error = self.calibration_error
                self.encoder_ready = not self.calibration_error
            return
        if self.state != CLOSED_LOOP:
            self.vel_dps = 0.0
            return
        if self.mode == POSITION:
            error = self.target["pos"] - self.pos_deg
            step = math.copysign(min(abs(error), abs(error) * min(1.0, 8.0 * dt),
                                     self.target["limit"] * dt), error)
            self.pos_deg += step
            self.vel_dps = step / dt if dt else 0.0
        elif self.mode == VELOCITY:
            want, ramp = self.target["vel"], self.target["ramp"]
            if ramp:
                self.vel_dps += max(-ramp * dt, min(ramp * dt, want - self.vel_dps))
            else:
                self.vel_dps = want
            self.pos_deg += self.vel_dps * dt
        else:
            accel = self.target["torque"] * 20000.0 - 4.0 * self.vel_dps
            limit = self.target["limit"]
            self.vel_dps = max(-limit, min(limit, self.vel_dps + accel * min(dt, 0.1)))
            self.pos_deg += self.vel_dps * dt

    def turn(self, degrees: float) -> None:
        """Simulate turning the rotor by hand."""
        self.pos_deg += degrees

    # -- identity and state ------------------------------------------------------
    def isConnected(self):
        return True

    def getFirmwareVersion(self):
        return self._read("getFirmwareVersion", 0, 3, 3)

    def getFirmwareCommit(self):
        return self._read("getFirmwareCommit", "fake")

    def getHardwareVersion(self):
        return self._read("getHardwareVersion", 3, 1, 1, 56)

    def getNodeId(self):
        return self._read("getNodeId", self.node)

    def setNodeId(self, node_id):
        status = self._write("setNodeId", node_id)
        if not status:
            self.node = node_id
        return status

    def getErrorCode(self):
        return self._read("getErrorCode", self.error)

    def getDebugErrorCode(self):
        return self._read("getDebugErrorCode", 0, 0, 0, 0, 0, 0)

    def getCANCommunicationStatus(self):
        return self._read("getCANCommunicationStatus", True, True)

    def getControllerState(self):
        self._advance()
        return self._read("getControllerState", self.state)

    def getControllerMode(self):
        return self._read("getControllerMode", self.mode)

    def getMotorState(self):
        self._advance()
        return self._read("getMotorState", self.calibrated, self.state != IDLE)

    def getMotorEncoderState(self):
        return self._read("getMotorEncoderState", False, self.encoder_ready)

    def getBusVoltage(self):
        return self._read("getBusVoltage", self.bus_v)

    def getBusCurrent(self):
        return self._read("getBusCurrent", 0.3 if self.state != IDLE else 0.0)

    def getBrakeCurrent(self):
        return self._read("getBrakeCurrent", 0.0)

    def getDriverTemperature(self):
        return self._read("getDriverTemperature", self.temp_c)

    def getMotorPhaseParameters(self):
        return self._read("getMotorPhaseParameters", 0.297, 1.1e-4 if self.calibrated else math.nan)

    def getCurrentControllerGains(self):
        good = self.calibrated
        return self._read("getCurrentControllerGains", 0.11 if good else math.nan, 297.0 if good else math.nan)

    def getIdqCurrents(self):
        return self._read("getIdqCurrents", 0.0, 0.0)

    def getMotorPhaseCurrents(self):
        return self._read("getMotorPhaseCurrents", 0.0, 0.0, 0.0)

    def getOutputPosition(self):
        self._advance()
        return self._read("getOutputPosition", self.pos_deg)

    def getMotorPosition(self):
        self._advance()
        return self._read("getMotorPosition", self.pos_deg / 360.0)

    def getOutputVelocity(self):
        self._advance()
        v = self.vel_dps if self.vel_override is None else self.vel_override
        return self._read("getOutputVelocity", v)

    def getOutputTorque(self):
        t = 0.0
        if self.state == CLOSED_LOOP:
            t = self.target["torque"] if self.mode == TORQUE else 0.001
        return self._read("getOutputTorque", t if self.torque_override is None else self.torque_override)

    def getMotorEncoderRawData(self):
        self._advance()
        resolution = self.ram["motor_encoder"][1]
        return self._read("getMotorEncoderRawData", int((self.pos_deg / 360.0 % 1.0) * resolution))

    def getTrajectoryDoneStatus(self):
        return self._read("getTrajectoryDoneStatus", abs(self.target["pos"] - self.pos_deg) < 0.5)

    # -- configuration -----------------------------------------------------------
    def enableBrakeResistor(self, ohm):
        status = self._write("enableBrakeResistor", ohm)
        if not status:
            self.ram["brake_resistor"] = [True, ohm]
        return status

    def disableBrakeResistor(self):
        status = self._write("disableBrakeResistor")
        if not status:
            self.ram["brake_resistor"] = [False, 0.0]
        return status

    def getBrakeResistorState(self):
        enabled, ohm = self.ram["brake_resistor"]
        return self._read("getBrakeResistorState", enabled, ohm, enabled, False)

    def saveConfigurations(self):
        status = self._write("saveConfigurations")
        if not status:
            self.eeprom, self.eeprom_calibrated = copy.deepcopy(self.ram), self.calibrated and self.encoder_ready
            self.eeprom_node = self.node
        return status

    def eraseConfigurations(self):
        status = self._write("eraseConfigurations")
        if not status:
            self.eeprom, self.eeprom_calibrated = copy.deepcopy(FACTORY), False
            self.eeprom_node = 0
        return status

    def rebootDriver(self):
        status = self._write("rebootDriver")
        if not status:
            self._boot()
        return status

    def clearDriverErrors(self):
        status = self._write("clearDriverErrors")
        if not status:
            self.error = 0
        return status

    def runCalibrationSequence(self):
        status = self._write("runCalibrationSequence")
        if not status:
            self._cal_start = self.clock()
            self.state = MOTOR_CAL
        return status

    # -- motion ------------------------------------------------------------------
    def setDeviceToActive(self):
        status = self._write("setDeviceToActive")
        if not status:
            self.state = CLOSED_LOOP
        return status

    def setDeviceToIdle(self):
        status = self._write("setDeviceToIdle")
        if not status:
            self.state, self.vel_dps, self._cal_start = IDLE, 0.0, None
        return status

    def _setpoint(self, name: str, args: tuple, mode: int, **target) -> int:
        status = self._write(name, *args)
        if not status:
            self.mode = mode
            self.target.update(target)
        return status

    def setPositionControl(self, angle, dps):
        return self._setpoint("setPositionControl", (angle, dps), POSITION, pos=angle, limit=dps)

    def setPositionControlWithFeedForward(self, angle, velocity_ff, torque_ff):
        return self._setpoint("setPositionControlWithFeedForward", (angle, velocity_ff, torque_ff), POSITION,
                              pos=angle, limit=360.0)

    def setVelocityControl(self, dps):
        return self._setpoint("setVelocityControl", (dps,), VELOCITY, vel=dps, ramp=0.0)

    def setVelocityRampControl(self, dps, ramp):
        return self._setpoint("setVelocityRampControl", (dps, ramp), VELOCITY, vel=dps, ramp=ramp)

    def setTorqueControl(self, torque, dps):
        return self._setpoint("setTorqueControl", (torque, dps), TORQUE, torque=torque, limit=dps)

    def setTrapezoidalTrajectoryControl(self, angle, dps, accel, decel):
        return self._setpoint("setTrapezoidalTrajectoryControl", (angle, dps, accel, decel), POSITION,
                              pos=angle, limit=dps)

    def setScurveTrajectoryControl(self, angle, dps, accel, jerk):
        return self._setpoint("setScurveTrajectoryControl", (angle, dps, accel, jerk), POSITION,
                              pos=angle, limit=dps)


def _add_setting_methods() -> None:
    """Give the fake one setter and getter per registry group (brake resistor is written out above)."""
    for g in GROUPS:
        if g.key == "brake_resistor":
            continue

        def setter(self, *args, _g=g):
            status = self._write(_g.setter, *args)
            if not status:
                self.ram[_g.key] = list(args)
            return status

        def getter(self, _g=g):
            return self._read(_g.getter, *self.ram[_g.key])

        setattr(FakeDriver, g.setter, setter)
        setattr(FakeDriver, g.getter, getter)


_add_setting_methods()


class FakeConnector:
    """Same shape as the real connector; the driver object survives reconnects like real EEPROM."""

    sdk_version = FAKE_SDK

    def __init__(self, drv: FakeDriver | None = None):
        self.drv = drv or FakeDriver()
        self.open_count = 0
        self.close_count = 0

    @contextmanager
    def __call__(self, port: str, node: int | None):
        self.open_count += 1
        if node is not None and node != self.drv.node:
            raise RuntimeError(f"Driver node {node} reports not connected")
        try:
            yield self.drv, None, self.drv.node
        finally:
            self.close_count += 1


def write_passed_probes(folder):
    path = folder / "probes.json"
    path.write_text(json.dumps(PASSED_PROBES))
    return path


def connector_factory(options: dict, log) -> FakeConnector:
    """For worker processes started by a test: picklable, passed as options["connector_factory"]."""
    return FakeConnector(FakeDriver(log_path=options.get("fake_log"),
                                    calibrated=bool(options.get("fake_calibrated"))))
