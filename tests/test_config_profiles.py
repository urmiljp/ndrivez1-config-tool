"""Motor profiles: strict validation, and the built-in 5010 equals the earlier setup file."""
import json
import pathlib

import pytest

from config_tool.driver.vendor_tables import DENYLIST, READ_ONLY_GETTERS
from config_tool import profiles
from config_tool.profiles import ProfileError
from config_tool.registry import BY_KEY, GROUPS

BUILTIN = profiles.load_builtin()

# The settings of the former config/ndrive_z1_5010.json, which were written to the driver on 2026-11-26.
SAVED_ON_DRIVER = [
    ("setMotorParameters", [7, 360, 10.0], "getMotorParameters", [7, 360, 10.0]),
    ("setMotorCalibrationParameters", [3.0, 5.0], "getMotorCalibrationParameters", [3.0, 5.0]),
    ("configureMotorEncoder", [1, 16384, False], "getMotorEncoderConfiguration", [1, 16384, False]),
    ("setGearBoxParameters", [1.0], "getGearBoxParameters", [1.0]),
    ("setDCBusTripLevels", [13.2, 25.0], "getDCBusTripLevels", [13.2, 25.0]),
    ("setRegenCurrentTripLevel", [5.0], "getRegenCurrentTripLevel", [5.0]),
    ("enableBrakeResistor", [2.0], "getBrakeResistorState", [True, 2.0]),
    ("setCurrentControllerBandwidth", [1000.0], "getCurrentControllerBandwidth", [1000.0]),
    ("setPositionControllerGain", [100.0], "getPositionControllerGain", [100.0]),
    ("setVelocityControllerGains", [0.0314, 0.0784], "getVelocityControllerGains", [0.0314, 0.0784]),
    ("setStartupConfigs", [False, False, False], "getStartupConfigs", [False, False, False]),
]


def edited(mutate) -> str:
    data = json.loads(profiles.dumps(BUILTIN.data))
    mutate(data)
    return json.dumps(data)


def test_builtin_profile_equals_what_was_saved_on_the_driver():
    rows = profiles.to_settings(BUILTIN)
    assert [(r["set"], r["args"], r["get"], r["expect"]) for r in rows] == SAVED_ON_DRIVER
    assert {r["group"]: r["abs_tol"] for r in rows}["dc_bus"] == 0.2


def test_every_builtin_profile_loads():
    found, problems = profiles.load_all(user_dir="/nonexistent")
    assert problems == [] and profiles.DEFAULT_ID in found


def test_registry_only_names_known_safe_calls():
    for g in GROUPS:
        assert g.getter in READ_ONLY_GETTERS
        for setter in g.setters():
            assert setter not in DENYLIST


def test_registry_names_exist_in_the_hardware_sdk():
    sdk = json.loads((pathlib.Path(__file__).parent / "data" / "sdk_methods.json").read_text())
    methods = sdk["classes"]["Driver"]
    for g in GROUPS:
        assert g.getter in methods
        assert all(s in methods for s in g.setters())


@pytest.mark.parametrize("mutate, message", [
    (lambda d: d.update(extra=1), "unknown key"),
    (lambda d: d.update(schema=2), "schema"),
    (lambda d: d.update(driver="Other"), "driver"),
    (lambda d: d.update(name=" "), "name"),
    (lambda d: d["settings"].update(emergencyStop={}), "unknown setting group"),
    (lambda d: d["settings"]["motor"].update(setNodeId=3), "unknown field"),
    (lambda d: d["settings"]["motor"].pop("kv"), "motor.kv is missing"),
    (lambda d: d["settings"]["motor"].update(pole_pairs=7.5), "whole number"),
    (lambda d: d["settings"]["motor"].update(pole_pairs=True), "must be a number"),
    (lambda d: d["settings"]["motor"].update(current_limit_a=200), "at most"),
    (lambda d: d["settings"]["motor"].update(current_limit_a="10"), "must be a number"),
    (lambda d: d["settings"]["motor"].update(kv=10 ** 400), "finite"),
    (lambda d: d["settings"]["motor_encoder"].update(type=99), "one of"),
    (lambda d: d["settings"]["calibration"].update(current_a=12.0), "above the current limit"),
    (lambda d: d["settings"]["dc_bus"].update(undervoltage_v=30.0), "below the over-voltage"),
    (lambda d: d["settings"]["startup"].update(closed_loop=True), "never energize"),
    (lambda d: d["settings"].pop("startup"), "'startup' is required"),
    (lambda d: d["settings"].pop("motor"), "'motor' is required"),
    (lambda d: d["supply"].update(max_v=40.0), "inside the bus voltage trip"),
    (lambda d: d["supply"].update(min_v="13"), "supply"),
])
def test_bad_profiles_are_rejected(mutate, message):
    with pytest.raises(ProfileError, match=message):
        profiles.parse(edited(mutate))


@pytest.mark.parametrize("text, message", [
    ("[]", "JSON object"),
    ("{", "not valid JSON"),
    ('{"schema": 1, "schema": 1}', "duplicate"),
    ('{"schema": NaN}', "not allowed"),
    (" " * (profiles.MAX_BYTES + 1), "larger than"),
])
def test_bad_files_are_rejected(text, message):
    with pytest.raises(ProfileError, match=message):
        profiles.parse(text)


def test_import_stores_a_new_profile_and_never_overwrites(tmp_path):
    text = edited(lambda d: d.update(name="My Gimbal 2804 / test"))
    p = profiles.import_profile(text, user_dir=tmp_path)
    assert p.id == "my_gimbal_2804_test" and not p.builtin
    found, problems = profiles.load_all(user_dir=tmp_path)
    assert found[p.id].data == p.data and problems == []
    with pytest.raises(ProfileError, match="already exists"):
        profiles.import_profile(text, user_dir=tmp_path)


def test_import_cannot_shadow_a_builtin_or_escape_the_folder(tmp_path):
    with pytest.raises(ProfileError, match="already exists"):
        profiles.import_profile(edited(lambda d: d.update(name="ndrive z1 5010 360kv")), user_dir=tmp_path)
    p = profiles.import_profile(edited(lambda d: d.update(name="../../etc/passwd")), user_dir=tmp_path)
    assert (tmp_path / f"{p.id}.json").is_file() and p.id == "etc_passwd"


def test_broken_user_file_is_reported_not_fatal(tmp_path):
    (tmp_path / "broken.json").write_text("{")
    found, problems = profiles.load_all(user_dir=tmp_path)
    assert profiles.DEFAULT_ID in found and len(problems) == 1


def test_a_user_file_adds_a_profile_but_cannot_shadow_a_builtin(tmp_path):
    (tmp_path / "second.json").write_text(edited(lambda d: d.update(name="Second motor")))
    (tmp_path / f"{profiles.DEFAULT_ID}.json").write_text(edited(lambda d: d.update(name="Impostor")))
    found, problems = profiles.load_all(user_dir=tmp_path)
    assert found["second"].name == "Second motor" and not found["second"].builtin
    assert found[profiles.DEFAULT_ID].builtin and len(problems) == 1 and "built-in" in problems[0]


def test_export_round_trip():
    data = profiles.export(BUILTIN.settings, "copy", BUILTIN.supply, "0.3.3")
    assert profiles.parse(profiles.dumps(data))["settings"] == BUILTIN.settings


def test_diff_finds_only_changed_groups():
    current = {k: dict(v) for k, v in BUILTIN.settings.items()}
    current["position_gain"]["pos_gain"] = 60.0
    current["dc_bus"]["overvoltage_v"] = 24.9  # within the driver's rounding
    del current["gearbox"]
    assert profiles.diff(BUILTIN.settings, current) == ["gearbox", "position_gain"]


def test_disabling_the_brake_resistor_uses_the_disable_call():
    g = BY_KEY["brake_resistor"]
    off = {"enabled": False, "resistance_ohm": 2.0}
    assert g.call(off) == ("disableBrakeResistor", [])
    assert profiles.values_match("brake_resistor", off, {"enabled": False, "resistance_ohm": 0.0})
