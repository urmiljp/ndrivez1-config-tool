"""Clamps and the motion watchdog. Pure: no I/O and no SDK."""
from __future__ import annotations

from config_tool.safety.limits import SafetyLimits

MAX_DRIVER_TEMP_C = 60.0
STATE_CLOSED_LOOP = 8


def finite(value, name: str) -> float:
    """A real, finite number. NaN would slip through min() and max(), so reject it first."""
    # The range test also rejects NaN, infinity and integers too large for a float.
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not -1e12 < value < 1e12:
        raise ValueError(f"{name} must be a finite number")
    return float(value)


def clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


class Watchdog:
    """Fed one sample per poll while the motor is active; returns why to stop, or None."""

    def __init__(self, limits: SafetyLimits, bus_window: tuple[float, float], now: float):
        self.limits, self.bus_window = limits, bus_window
        self.reset(now)

    def reset(self, now: float) -> None:
        self._last = now
        self._missed = self._fast = self._strong = 0
        self._speed_ceiling = self.limits.max_vel_dps
        self._lower_when_slow = False

    def torque_mode(self, on: bool) -> None:
        """Torque mode may run up to max_torque_speed_dps.

        After leaving it, the higher ceiling stays until the rotor has slowed down.
        """
        if on:
            self._speed_ceiling, self._lower_when_slow = self.limits.max_torque_speed_dps, False
        else:
            self._lower_when_slow = True

    def check(self, sample: dict, now: float) -> str | None:
        lim = self.limits
        gap, self._last = now - self._last, now
        self._missed = self._missed + 1 if gap > lim.deadline_factor * lim.period_s else 0
        if self._missed > lim.max_missed:
            return f"{self._missed} missed deadlines in a row"
        if gap > lim.max_missed * lim.deadline_factor * lim.period_s:
            return f"the control loop stalled for {gap:.2f} s"
        if sample["error"] != 0:
            return f"driver error {sample['error']} ({sample.get('error_name', '')})"
        if sample["state"] != STATE_CLOSED_LOOP:
            return f"the driver left closed-loop control (state {sample['state']})"
        try:
            vel, torque = finite(sample["vel_dps"], "velocity"), finite(sample["torque_nm"], "torque")
        except ValueError as e:
            return str(e)
        if self._lower_when_slow and abs(vel) <= lim.vel_trip_factor * lim.max_vel_dps:
            self._speed_ceiling, self._lower_when_slow = lim.max_vel_dps, False
        self._fast = self._fast + 1 if abs(vel) > lim.vel_trip_factor * self._speed_ceiling else 0
        if self._fast >= lim.trip_samples:
            return f"over speed: {vel:.0f} deg/s"
        self._strong = self._strong + 1 if abs(torque) > lim.torque_trip_factor * lim.max_torque_nm else 0
        if self._strong >= lim.trip_samples:
            return f"over torque: {torque:.3f} Nm"
        temp, bus = sample.get("temp_c"), sample.get("bus_v")
        if temp is not None and not temp <= MAX_DRIVER_TEMP_C:
            return f"driver temperature {temp:.1f} C"
        if bus is not None and not self.bus_window[0] <= bus <= self.bus_window[1]:
            return f"bus voltage {bus:.2f} V is outside {self.bus_window[0]}-{self.bus_window[1]} V"
        return None
