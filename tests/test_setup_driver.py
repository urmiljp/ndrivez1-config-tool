"""Setup tool: nothing is written without go, and nothing bad is ever saved."""
import pytest

from tests.test_calibrate import Clock, FakeDriver
from config_tool.driver.calibrate_driver import EXPECTED_CALIB, EXPECTED_SDK, Abort
from config_tool.driver.setup_driver import GuardedDriver, calibrate, configure, erase, load_config, matches, verify

CONFIG = load_config()
quiet = {"log": lambda *_: None}


class SetupFake(FakeDriver):
    """FakeDriver whose settings can be written and read back."""

    def __init__(self, configured=False, ignore=(), **kw):
        super().__init__(**kw)
        self.store = {s["get"]: list(s["expect"]) if configured else [0] * len(s["expect"])
                      for s in CONFIG["settings"]}
        self.ignore = ignore
        self.extra = {"getNodeId": (0, 0), "getCurrentFilter": (0, 1.0), "getEncoderDataFilter": (0, 0.5),
                      "getMotorEncoderBandwidth": (0, 1000.0)}

    def __getattr__(self, name):
        setting = next((s for s in CONFIG["settings"] if s["set"] == name), None)
        if setting:
            def setter(*_args):
                self.calls.append(name)
                if name not in self.ignore:
                    self.store[setting["get"]] = list(setting["expect"])
                return 0
            return setter
        return super().__getattr__(name)

    def _default(self, name):
        if name in self.store:
            return (0, *self.store[name])
        if name in ("saveConfigurations", "eraseConfigurations", "rebootDriver"):
            return 0
        return self.extra[name] if name in self.extra else super()._default(name)


def writes(drv):
    return [c for c in drv.calls if not c.startswith("get")]


def run_configure(drv, go=True):
    return configure(drv, EXPECTED_SDK, CONFIG, go, sleep=lambda _: None, **quiet)


def run_calibrate(drv, go=True):
    clock = Clock()
    return calibrate(drv, EXPECTED_SDK, CONFIG, go, clock=clock, sleep=clock.sleep, **quiet)


def test_calibration_tool_matches_default_profile():
    s = next(s for s in CONFIG["settings"] if s["set"] == "setMotorCalibrationParameters")
    assert tuple(s["expect"]) == EXPECTED_CALIB


def test_config_never_enables_closed_loop_at_boot():
    s = next(s for s in CONFIG["settings"] if s["set"] == "setStartupConfigs")
    assert s["args"] == [False, False, False]


@pytest.mark.parametrize("stage", [
    lambda d: erase(d, EXPECTED_SDK, False, **quiet),
    lambda d: run_configure(d, go=False),
    lambda d: run_calibrate(d, go=False),
    lambda d: verify(d, CONFIG, **quiet),
])
def test_without_go_only_reads(stage):
    drv = SetupFake(configured=True)
    stage(drv)
    assert writes(drv) == []


def test_erase_then_reboot():
    drv = SetupFake()
    erase(drv, EXPECTED_SDK, True, sleep=lambda _: None, **quiet)
    assert writes(drv) == ["eraseConfigurations", "rebootDriver"]


def test_configure_applies_all_then_saves_once():
    drv = SetupFake()
    run_configure(drv)
    expected = [s["set"] for s in CONFIG["settings"]] + ["saveConfigurations", "rebootDriver"]
    assert writes(drv) == expected


def test_setting_that_does_not_stick_is_never_saved():
    drv = SetupFake(ignore=("setDCBusTripLevels",))
    with pytest.raises(Abort):
        run_configure(drv)
    assert "saveConfigurations" not in drv.calls


@pytest.mark.parametrize("override", [
    {"getControllerState": (0, 8)}, {"getBusVoltage": (0, 12.0)}, {"getFirmwareVersion": (0, 0, 3, 6)},
])
def test_preflight_blocks_writes(override):
    drv = SetupFake(**override)
    with pytest.raises(Abort):
        run_configure(drv)
    assert writes(drv) == []


def test_calibrate_saves_only_after_passing():
    drv = SetupFake(configured=True)
    assert run_calibrate(drv)["saved"]
    assert writes(drv) == ["runCalibrationSequence", "setDeviceToIdle", "saveConfigurations", "rebootDriver"]


@pytest.mark.parametrize("kw", [
    {"states": ()},
    {"getErrorCode": lambda d: (0, 21 if d.running else 0)},
    {"getMotorEncoderState": (0, False, False)},
])
def test_failed_calibration_is_never_saved(kw):
    drv = SetupFake(configured=True, **kw)
    with pytest.raises(Abort):
        run_calibrate(drv)
    assert "saveConfigurations" not in drv.calls


def test_calibrate_refuses_unconfigured_driver():
    drv = SetupFake()
    with pytest.raises(Abort):
        run_calibrate(drv)
    assert writes(drv) == []


@pytest.mark.parametrize("name", ["emergencyStop", "setNodeId", "setDeviceToActive", "setPositionControl"])
def test_guard_refuses_unlisted_calls(name):
    with pytest.raises(PermissionError):
        getattr(GuardedDriver(SetupFake(), ("saveConfigurations",)), name)


def test_matching_is_strict_about_booleans_and_tolerant_about_rounding():
    trip = {"expect": [13.2, 25.0], "abs_tol": 0.2}
    assert matches(trip, [13.15, 24.9]) and not matches(trip, [10.0, 25.0])
    assert not matches({"expect": [True, 2.0]}, [False, 2.0, True, False])
