"""Every driver setting the tool knows: the only place that names SDK setters and getters.

Profiles carry values keyed by group and field, never method names, so an imported
file can only ever reach the calls listed here.

Setter and getter names are checked against the 0.1.8-beta SDK.
The min/max limits are sanity bounds chosen for this tool, NOT vendor datasheet
ratings. TODO: confirm the NDrive Z1 current rating before raising MAX_CURRENT_A.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from config_tool.driver.vendor_tables import ENCODER_TYPE_NAMES

MAX_CURRENT_A = 25.0  # the vendor's value for the 5010; driver rating not yet confirmed
BUS_MIN_LIMIT_V, BUS_MAX_LIMIT_V = 8.0, 59.92  # factory trip levels read from this driver


@dataclass(frozen=True)
class Field:
    key: str
    label: str
    kind: str  # "int" | "float" | "bool" | "choice"
    unit: str = ""
    min: float | None = None
    max: float | None = None
    choices: tuple[tuple[int, str], ...] = ()
    must_be: bool | None = None  # the only value this tool allows

    def check(self, value):
        """Return the normalised value, or raise ValueError with a readable reason."""
        if self.kind == "bool":
            if not isinstance(value, bool):
                raise ValueError("must be true or false")
            if self.must_be is not None and value != self.must_be:
                raise ValueError(f"must be {str(self.must_be).lower()} (the driver must never energize at power-on)")
            return value
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError("must be a number")
        if not -1e12 < value < 1e12 or not math.isfinite(value):
            raise ValueError("must be a finite number")
        if self.kind in ("int", "choice"):
            if value != int(value):
                raise ValueError("must be a whole number")
            value = int(value)
        else:
            value = float(value)
        if self.kind == "choice" and value not in dict(self.choices):
            raise ValueError(f"must be one of {[c for c, _ in self.choices]}")
        if self.min is not None and value < self.min:
            raise ValueError(f"must be at least {self.min:g}")
        if self.max is not None and value > self.max:
            raise ValueError(f"must be at most {self.max:g}")
        return value


@dataclass(frozen=True)
class Group:
    """One setter and its getter. Fields are in the order of the setter's arguments."""

    key: str
    label: str
    section: str
    setter: str
    getter: str
    fields: tuple[Field, ...]
    abs_tol: float = 1e-4
    needs_calibration: bool = False  # inferred: changing it likely invalidates calibration

    def field(self, key: str) -> Field:
        return next(f for f in self.fields if f.key == key)

    def call(self, values: dict) -> tuple[str, list]:
        return self.setter, [values[f.key] for f in self.fields]

    def expect(self, values: dict) -> list:
        """What the getter should return (a prefix of it) once `values` are applied."""
        return [values[f.key] for f in self.fields]

    def decode(self, actual: list) -> dict:
        if len(actual) < len(self.fields):
            raise ValueError(f"{self.getter} returned {actual}, expected {len(self.fields)} values")
        out = {}
        for f, v in zip(self.fields, actual):
            if f.kind == "bool":
                out[f.key] = bool(v)
            elif f.kind in ("int", "choice"):
                out[f.key] = int(v)
            else:
                out[f.key] = float(v)
        return out

    def setters(self) -> tuple[str, ...]:
        return (self.setter,)


@dataclass(frozen=True)
class BrakeResistorGroup(Group):
    """Enable takes the resistance; disable takes nothing."""

    def call(self, values: dict) -> tuple[str, list]:
        if values["enabled"]:
            return self.setter, [values["resistance_ohm"]]
        return "disableBrakeResistor", []

    def expect(self, values: dict) -> list:
        return [True, values["resistance_ohm"]] if values["enabled"] else [False]

    def setters(self) -> tuple[str, ...]:
        return (self.setter, "disableBrakeResistor")


def F(key, label, unit="", lo=None, hi=None):
    return Field(key, label, "float", unit, lo, hi)


def I(key, label, unit="", lo=None, hi=None):  # noqa: E743 - short table helper
    return Field(key, label, "int", unit, lo, hi)


def B(key, label, must_be=None):
    return Field(key, label, "bool", must_be=must_be)


# Tuple order is the order in which settings are applied.
GROUPS: tuple[Group, ...] = (
    Group("motor", "Motor", "Motor", "setMotorParameters", "getMotorParameters", (
        I("pole_pairs", "Pole pairs", "", 1, 50),
        I("kv", "kV rating", "rpm/V", 1, 10000),
        F("current_limit_a", "Current limit", "A", 0.5, MAX_CURRENT_A),
    ), needs_calibration=True),
    Group("calibration", "Calibration drive", "Motor",
          "setMotorCalibrationParameters", "getMotorCalibrationParameters", (
              F("voltage_v", "Calibration voltage", "V", 0.5, 12.0),
              F("current_a", "Calibration current", "A", 0.5, MAX_CURRENT_A),
          )),
    Group("motor_encoder", "Motor encoder", "Encoder",
          "configureMotorEncoder", "getMotorEncoderConfiguration", (
              Field("type", "Encoder type", "choice", choices=tuple(ENCODER_TYPE_NAMES.items())),
              I("resolution", "Resolution", "counts/rev", 1, 4_194_304),
              B("use_index", "Use index pin"),
          ), needs_calibration=True),
    Group("gearbox", "Gearbox", "Motor", "setGearBoxParameters", "getGearBoxParameters", (
        F("ratio", "Gear ratio", ":1", 0.05, 1000.0),
    )),
    Group("dc_bus", "Bus voltage trips", "Protection", "setDCBusTripLevels", "getDCBusTripLevels", (
        F("undervoltage_v", "Under-voltage trip", "V", BUS_MIN_LIMIT_V, BUS_MAX_LIMIT_V),
        F("overvoltage_v", "Over-voltage trip", "V", BUS_MIN_LIMIT_V, BUS_MAX_LIMIT_V),
    ), abs_tol=0.2),
    Group("regen", "Regeneration", "Protection", "setRegenCurrentTripLevel", "getRegenCurrentTripLevel", (
        F("trip_a", "Regen current trip", "A", 0.0, MAX_CURRENT_A),
    )),
    BrakeResistorGroup("brake_resistor", "Brake resistor", "Protection",
                       "enableBrakeResistor", "getBrakeResistorState", (
                           B("enabled", "Brake resistor fitted"),
                           F("resistance_ohm", "Resistance", "Ω", 0.1, 100.0),
                       )),
    Group("current_bandwidth", "Current loop", "Control",
          "setCurrentControllerBandwidth", "getCurrentControllerBandwidth", (
              F("bandwidth", "Current bandwidth", "", 10.0, 5000.0),
          )),
    Group("position_gain", "Position loop", "Control",
          "setPositionControllerGain", "getPositionControllerGain", (
              F("pos_gain", "Position gain", "", 0.0, 250.0),
          )),
    Group("velocity_gains", "Velocity loop", "Control",
          "setVelocityControllerGains", "getVelocityControllerGains", (
              F("vel_gain", "Velocity gain", "", 0.0, 5.0),
              F("vel_integrator_gain", "Velocity integrator", "", 0.0, 50.0),
          )),
    Group("current_filter", "Current filter", "Control", "setCurrentFilter", "getCurrentFilter", (
        F("value", "Current filter", "", 0.001, 1.0),
    )),
    Group("encoder_filter", "Encoder data filter", "Encoder",
          "setEncoderDataFilter", "getEncoderDataFilter", (
              F("value", "Encoder data filter", "", 0.001, 1.0),
          )),
    Group("encoder_bandwidth", "Encoder bandwidth", "Encoder",
          "setMotorEncoderBandwidth", "getMotorEncoderBandwidth", (
              F("bandwidth", "Encoder bandwidth", "", 1.0, 5000.0),
          )),
    Group("startup", "Power-on behaviour", "Protection", "setStartupConfigs", "getStartupConfigs", (
        B("index_search", "Index search at boot", must_be=False),
        B("encoder_matching", "Encoder matching at boot", must_be=False),
        B("closed_loop", "Closed loop at boot", must_be=False),
    )),
)
BY_KEY: dict[str, Group] = {g.key: g for g in GROUPS}


def cross_check(settings: dict) -> list[str]:
    """Rules spanning several fields. Groups that are absent are skipped."""
    errors = []
    motor, calib, bus = settings.get("motor"), settings.get("calibration"), settings.get("dc_bus")
    if motor and calib and calib["current_a"] > motor["current_limit_a"]:
        errors.append(f"calibration current {calib['current_a']:g} A is above the "
                      f"current limit {motor['current_limit_a']:g} A")
    if bus and bus["undervoltage_v"] >= bus["overvoltage_v"]:
        errors.append("under-voltage trip must be below the over-voltage trip")
    return errors
