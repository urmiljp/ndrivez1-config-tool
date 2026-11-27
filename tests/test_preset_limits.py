"""Motion limits come from the selected motor preset."""
import copy
import json

import pytest

from config_tool import motion, profiles
from config_tool.profiles import ProfileError
from config_tool.safety.limits import LIMITS, MAX_PRESET_SPEED_DPS, kt_nm_per_amp, limits_for
from config_tool.safety.watchdog import Watchdog
from tests.test_config_motion import MotionRig
from tests.test_config_service import Rig

PRESET = profiles.load_builtin()


def preset_data(name="Other", **motion_block):
    """The built-in preset under another name; motion_block replaces fields, `remove=True` drops the block."""
    data = copy.deepcopy(PRESET.data)
    data["name"] = name
    if motion_block.pop("remove", False):
        del data["motion"]
    else:
        data["motion"].update(motion_block)
    return data


def as_profile(data):
    return profiles.Profile("other", profiles.validate(data))


def use(rig, data):
    rig.s.import_profile(json.dumps(data))  # imports and selects


# -- the file ------------------------------------------------------------------------
def test_the_built_in_preset():
    assert PRESET.name == "5010 360 kV, 4S"
    assert PRESET.motion == {"max_speed_dps": 1300.0, "max_torque_nm": 0.08, "velocity_integrator": 3.0}
    limits = limits_for(PRESET)
    assert limits.max_vel_dps == limits.max_torque_speed_dps == 1300.0 and limits.max_torque_nm == 0.08
    assert limits.velocity_mode_integrator == 3.0 and limits.integrator_for_vel_gain == 0.0314
    assert limits.max_missed == LIMITS.max_missed and limits.hold_vel_dps == LIMITS.hold_vel_dps


def test_a_preset_without_a_block_gets_the_defaults():
    limits = limits_for(as_profile(preset_data(remove=True)))
    assert limits == LIMITS and limits.velocity_mode_integrator is None
    assert (limits.max_vel_dps, limits.max_torque_speed_dps, limits.max_torque_nm) == (360.0, 360.0, 0.08)


@pytest.mark.parametrize("change, message", [
    ({"max_speed_dps": 0}, "max_speed_dps"),
    ({"max_speed_dps": MAX_PRESET_SPEED_DPS + 1}, "max_speed_dps"),
    ({"max_speed_dps": "1300"}, "must be a number"),
    ({"max_torque_nm": 0}, "above 0"),
    ({"max_torque_nm": -0.1}, "above 0"),
    ({"max_torque_nm": 0.3}, "current limit can produce"),  # 10 A is about 0.23 Nm
    ({"max_torque_nm": True}, "must be a number"),
    ({"velocity_integrator": -1}, "velocity_integrator"),
    ({"velocity_integrator": 1000}, "velocity_integrator"),
    ({"max_accel": 1}, "motion must have"),
])
def test_a_bad_block_is_rejected(change, message):
    with pytest.raises(ProfileError, match=message):
        profiles.validate(preset_data(**change))


@pytest.mark.parametrize("block", [None, [], {}, {"max_speed_dps": 100}])
def test_an_incomplete_block_is_rejected(block):
    data = preset_data()
    data["motion"] = block
    with pytest.raises(ProfileError, match="motion must have"):
        profiles.validate(data)


# -- in the tool ----------------------------------------------------------------------
def test_ranges_and_limits_follow_the_selected_preset(tmp_path):
    rig = Rig(tmp_path)
    state = rig.s.state()
    assert state["limits"] == {"preset": PRESET.name, "from_preset": True, "max_speed_dps": 1300.0,
                               "max_torque_nm": 0.08}
    assert state["ranges"]["velocity"]["velocity"] == {"min": -1300.0, "max": 1300.0, "default": 30.0}
    assert state["ranges"]["torque"]["speed"] == {"min": 1.0, "max": 1300.0, "default": 1300.0}
    assert state["ranges"]["position"]["angle"] == {"min": 0.0, "max": 360.0, "default": None}
    use(rig, preset_data("Gentle", max_speed_dps=50, max_torque_nm=0.005))
    ranges = rig.s.state()["ranges"]
    assert ranges["velocity"]["velocity"]["max"] == 50.0 and ranges["position"]["speed"]["default"] == 50.0
    assert ranges["torque"]["torque"] == {"min": -0.005, "max": 0.005, "default": 0.005}
    use(rig, preset_data("Plain", remove=True))
    assert rig.s.state()["limits"]["from_preset"] is False
    assert rig.s.state()["ranges"]["velocity"]["velocity"]["max"] == 360.0


def test_activation_names_the_limits_and_uses_them(tmp_path):
    rig = MotionRig(tmp_path)
    use(rig, preset_data("Stronger", max_speed_dps=600, max_torque_nm=0.15))
    plan = rig.s.plan("activate")
    assert any("preset 'Stronger': up to 600 °/s and 0.15 Nm" in w for w in plan["warnings"]), plan["warnings"]
    rig.s.confirm(plan["plan_id"], "GO")
    rig.s.run_pending()
    cap = rig.drv.ram["motor"][2]
    assert cap == pytest.approx(0.15 / kt_nm_per_amp(360), abs=0.01) and cap == pytest.approx(6.52)
    assert rig.s.motion.limits.max_vel_dps == rig.s.watchdog.limits.max_vel_dps == 600.0
    rig.s.motion_command("velocity", {"velocity": 5000.0})
    assert rig.drv.calls[-1] == ("setVelocityControl", 600.0)


def test_changing_the_preset_drops_a_prepared_activation(tmp_path):
    rig = MotionRig(tmp_path)
    plan = rig.s.plan("activate")
    use(rig, preset_data("Stronger", max_torque_nm=0.15))
    with pytest.raises(Exception, match="no longer valid"):
        rig.s.confirm(plan["plan_id"], "GO")


@pytest.mark.parametrize("block, below, above", [
    ({}, 1500.0, 1600.0),  # 1.2 x 1300
    ({"remove": True}, 420.0, 450.0),  # 1.2 x 360
])
def test_the_watchdog_trips_above_the_preset_speed(block, below, above):
    limits = limits_for(as_profile(preset_data(**block)))
    for speed, trips in ((below, False), (above, True)):
        dog = Watchdog(limits, (13.0, 17.0), 0.0)
        sample = {"error": 0, "state": 8, "vel_dps": speed, "torque_nm": 0.0}
        assert any([dog.check(sample, 0.0) for _ in range(limits.trip_samples)]) is trips, speed


@pytest.mark.parametrize("change", [
    lambda r: use(r, preset_data("Plain", remove=True)),
    lambda r: r.drv.ram.update(velocity_gains=[0.02, 0.05]),  # not the gain the integrator was chosen for
])
def test_the_driver_keeps_its_own_integrator(tmp_path, change):
    rig = MotionRig(tmp_path)
    change(rig)
    original = list(rig.drv.ram["velocity_gains"])
    rig.activate()
    rig.s.motion_command("velocity", {"velocity": 30.0})
    assert rig.drv.ram["velocity_gains"] == pytest.approx(original)


# -- export -------------------------------------------------------------------------
def exported(rig):
    return profiles.parse(rig.s.export_driver("From driver")["text"])


def test_export_carries_the_presets_limits(tmp_path):
    rig = Rig(tmp_path)
    assert exported(rig)["motion"] == PRESET.motion


def test_export_fits_the_limits_to_the_driver(tmp_path):
    rig = Rig(tmp_path)
    rig.drv.ram["motor"] = [7, 360, 2.0]  # 2 A gives 0.0459 Nm
    rig.drv.ram["calibration"] = [1.0, 1.0]
    rig.drv.ram["velocity_gains"] = [0.02, 0.05]
    rig.s.disconnect()
    rig.s.connect()
    assert exported(rig)["motion"] == {"max_speed_dps": 1300.0, "max_torque_nm": 0.0459}


def test_export_without_a_block_stays_without(tmp_path):
    rig = Rig(tmp_path)
    use(rig, preset_data("Plain", remove=True))
    assert "motion" not in exported(rig)


def test_input_ranges_cover_every_mode():
    ranges = motion.input_ranges(LIMITS)
    assert {mode: set(params) for mode, params in ranges.items()} == {
        key: set(mode.params) for key, mode in motion.MODES.items()}
