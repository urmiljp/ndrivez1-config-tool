"""Safety behaviour of the calibration tool, against a fake driver (no hardware)."""
import gc
import math
import weakref

import pytest

from config_tool.driver.calibrate_driver import EXPECTED_SDK, CalibrationDriver, execute


class FakeDriver:
    """Walks through `states` after runCalibrationSequence; one entry per state read."""

    def __init__(self, states=(4, 4, 7, 7, 1), calibrated=False, error=0, **override):
        self.calls = []
        self.script = list(states)
        self.running = False
        self.state = 1
        self.calibrated = calibrated
        self.ready = False
        self.error = error
        self.override = override

    def __getattr__(self, name):
        def f(*_a):
            self.calls.append(name)
            if name in self.override:
                v = self.override[name]
                return v(self) if callable(v) else v
            return self._default(name)
        return f

    def _default(self, name):
        if name == "clearDriverErrors":
            self.error = 0
            return 0
        if name in ("runCalibrationSequence", "runEncoderCalibration"):
            self.running = True
            return 0
        if name == "setDeviceToIdle":
            self.running, self.state = False, 1
            return 0
        if name == "getControllerState":
            if self.running and self.script:
                self.state = self.script.pop(0)
                if not self.script and self.state == 1:
                    self.calibrated = self.ready = True
            return (0, self.state)
        table = {
            "getFirmwareVersion": (0, 0, 3, 3),
            "getMotorParameters": (0, 7, 360, 25.0),
            "getMotorCalibrationParameters": (0, 3.0, 5.0),
            "getMotorEncoderConfiguration": (0, 1, 16384, False),
            "getMotorState": (0, self.calibrated, False),
            "getIdqCurrents": (0, 0.0, 0.0),
            "getErrorCode": (0, self.error),
            "getBusVoltage": (0, 16.3),
            "getBusCurrent": (0, 0.0),
            "getBrakeCurrent": (0, 0.0),
            "getDriverTemperature": (0, 28.0),
            "getMotorPosition": (0, 0.28),
            "getMotorPhaseParameters": (0, 0.33, 1e-4 if self.calibrated else math.nan),
            "getCurrentControllerGains": (0, 0.1, 300.0),
            "getMotorEncoderState": (0, False, self.ready),
            "getDebugErrorCode": (0, 0, 0, 0, 0, 0, 0),
        }
        return table[name]


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t

    def sleep(self, s):
        self.t += s


def go(drv, armed=True, sdk=EXPECTED_SDK, **kw):
    clock = Clock()
    return execute(drv, sdk, armed, clock=clock, sleep=clock.sleep, log=lambda *_: None, **kw)


def non_getters(drv):
    return [c for c in drv.calls if not c.startswith("get")]


def test_dry_run_only_reads():
    drv = FakeDriver()
    report = go(drv, armed=False)
    assert "aborted" not in report and non_getters(drv) == []


@pytest.mark.parametrize("name", ["saveConfigurations", "rebootDriver", "setDeviceToActive",
                                  "setMotorParameters", "emergencyStop"])
def test_armed_guard_still_refuses(name):
    with pytest.raises(PermissionError):
        getattr(CalibrationDriver(FakeDriver(), ("runCalibrationSequence",)), name)


def test_success_calibrates_once_then_idles():
    drv = FakeDriver()
    report = go(drv)
    assert report["result"]["passed"]
    assert report["run"]["states_seen"] == [4, 7, 1]
    assert non_getters(drv) == ["runCalibrationSequence", "setDeviceToIdle"]


@pytest.mark.parametrize("override", [
    {"getFirmwareVersion": (0, 0, 3, 6)},
    {"getBusVoltage": (0, 12.0)},
    {"getErrorCode": (0, 9)},
    {"getMotorState": (0, True, False), "getMotorEncoderState": (0, False, True)},
    {"getMotorParameters": (0, 14, 360, 25.0)},
])
def test_preflight_failure_never_calibrates(override):
    drv = FakeDriver(**override)
    report = go(drv)
    assert "aborted" in report and "runCalibrationSequence" not in drv.calls


def test_wrong_sdk_never_calibrates():
    drv = FakeDriver()
    assert "aborted" in go(drv, sdk="0.1.10-beta")
    assert "runCalibrationSequence" not in drv.calls


@pytest.mark.parametrize("override", [
    {"getErrorCode": lambda d: (0, 10 if d.running else 0)},
    {"getBusCurrent": lambda d: (2 if d.running else 0, 0.0)},
    {"getDriverTemperature": lambda d: (0, 90.0 if d.running else 28.0)},
    {"runCalibrationSequence": 1},
])
def test_fault_during_run_idles(override):
    drv = FakeDriver(**override)
    report = go(drv)
    assert "aborted" in report and "setDeviceToIdle" in drv.calls


@pytest.mark.parametrize("states", [(), (4,) * 5000, (8,)])
def test_no_start_hang_or_closed_loop_idles(states):
    drv = FakeDriver(states=states)
    report = go(drv)
    assert "aborted" in report and drv.calls.count("setDeviceToIdle") == 1


def test_brief_idle_between_stages_does_not_end_run():
    drv = FakeDriver(states=(4, 4, 1, 1, 7, 7, 1))
    report = go(drv)
    assert report["run"]["states_seen"] == [4, 1, 7, 1]
    assert report["result"]["passed"]


def test_ctrl_c_idles():
    def boom(d):
        if d.running:
            raise KeyboardInterrupt
        return (0, 16.3)

    drv = FakeDriver(getBusVoltage=boom)
    assert "aborted" in go(drv)
    assert "setDeviceToIdle" in drv.calls


def test_encoder_only_clears_error_21_then_calibrates_encoder():
    drv = FakeDriver(states=(7, 7, 1), calibrated=True, error=21)
    report = go(drv, encoder_only=True)
    assert report["result"]["passed"]
    assert non_getters(drv) == ["clearDriverErrors", "runEncoderCalibration", "setDeviceToIdle"]


def test_encoder_only_dry_run_does_not_clear_errors():
    drv = FakeDriver(calibrated=True, error=21)
    assert "aborted" not in go(drv, armed=False, encoder_only=True)
    assert non_getters(drv) == []


@pytest.mark.parametrize("kw", [{"calibrated": True, "error": 9}, {"calibrated": False}])
def test_encoder_only_preflight_refuses(kw):
    drv = FakeDriver(**kw)
    assert "aborted" in go(drv, encoder_only=True)
    assert "runEncoderCalibration" not in drv.calls


def flaky(status, failures):
    """getBusCurrent that fails `failures` times in a row once calibration is running."""
    left = [failures]

    def f(d):
        if d.running and left[0] > 0:
            left[0] -= 1
            return (status, 0.0)
        return (0, 0.0)

    return f


def test_timeouts_within_tolerance_are_ridden_through():
    report = go(FakeDriver(getBusCurrent=flaky(2, 2)), max_timeouts=3)
    assert report["result"]["passed"] and len(report["run"]["timeouts"]) == 2


@pytest.mark.parametrize("status,failures,tolerance", [(2, 1, 0), (2, 4, 3), (1, 1, 3)])
def test_timeouts_beyond_tolerance_or_other_status_idle(status, failures, tolerance):
    drv = FakeDriver(getBusCurrent=flaky(status, failures))
    assert "aborted" in go(drv, max_timeouts=tolerance)
    assert "setDeviceToIdle" in drv.calls


def test_no_driver_reference_survives_a_run():
    drv = FakeDriver()
    ref = weakref.ref(drv)
    go(drv)
    del drv
    gc.collect()
    assert ref() is None
