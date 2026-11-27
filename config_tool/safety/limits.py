"""Motion limits.

The speed and torque ceilings come from the selected motor preset (its "motion" block).
Everything else here applies to every motor.
"""
from __future__ import annotations

import dataclasses
import math
from dataclasses import dataclass

KT_NM_RPM_PER_AMP = 8.27  # torque constant Kt [Nm/A] = 8.27 / kV [rpm/V]
# The page counts turns from 20 encoder reads a second, which is wrong above 3600 deg/s.
MAX_PRESET_SPEED_DPS = 3000.0


@dataclass(frozen=True)
class SafetyLimits:
    # These defaults are used for a preset without a "motion" block.
    max_torque_nm: float = 0.08
    max_vel_dps: float = 360.0  # largest speed that may be commanded
    # Torque mode's speed-limit argument. The driver caps torque at vel_gain * (this speed - actual
    # speed), so a low value starves the torque. An unloaded rotor can reach this speed.
    max_torque_speed_dps: float = 360.0
    # Velocity modes may use a stiffer integrator than the driver's own, for smoother low speed. It is
    # used only while the driver's velocity gain is the one it was chosen for. None: the driver's own.
    velocity_mode_integrator: float | None = None
    integrator_for_vel_gain: float | None = None
    # The same for every motor.
    hold_vel_dps: float = 90.0  # speed used for the "hold here" command on activation
    max_move_deg: float = 360.0  # largest position change per command
    max_accel_dps2: float = 3600.0
    max_jerk_dps3: float = 36000.0
    heartbeat_timeout_s: float = 2.0  # UI silence that stops motion or calibration
    poll_hz: float = 20.0  # TODO: set from the measured SDK latency
    deadline_factor: float = 2.0  # a poll interval above factor * period is a missed deadline
    max_missed: int = 5
    vel_trip_factor: float = 1.2  # trip above factor * max_vel_dps
    torque_trip_factor: float = 1.5  # trip above factor * max_torque_nm
    trip_samples: int = 3  # consecutive over-limit samples before tripping
    activate_timeout_s: float = 1.0

    @property
    def period_s(self) -> float:
        return 1.0 / self.poll_hz


LIMITS = SafetyLimits()


def limits_for(profile, base: SafetyLimits = LIMITS) -> SafetyLimits:
    """`base` with the speed, torque and integrator of the preset's "motion" block, if it has one."""
    motion = profile.motion
    if motion is None:
        return base
    vel_gain = profile.settings.get("velocity_gains", {}).get("vel_gain")
    return dataclasses.replace(
        base, max_vel_dps=motion["max_speed_dps"], max_torque_speed_dps=motion["max_speed_dps"],
        max_torque_nm=motion["max_torque_nm"], integrator_for_vel_gain=vel_gain,
        velocity_mode_integrator=None if vel_gain is None else motion.get("velocity_integrator"))


def same_gain(a: float, b: float) -> bool:
    """Equal apart from the driver storing gains as 32-bit floats."""
    return math.isclose(a, b, rel_tol=1e-3, abs_tol=1e-4)


def kt_nm_per_amp(kv: float) -> float:
    return KT_NM_RPM_PER_AMP / kv
