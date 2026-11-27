"""The read-only proxy reaches only allowlisted, side-effect-free getters."""
import json
import pathlib

import pytest

from config_tool.driver.connection import ReadOnlyDriver
from config_tool.driver.vendor_tables import DENYLIST, READ_ONLY_GETTERS


class FakeDriver:
    def __init__(self):
        self.calls = []

    def __getattr__(self, name):
        def f(*a):
            self.calls.append(name)
            return (0, 1.0)
        return f


def test_allowlist_contains_only_getters():
    for name in READ_ONLY_GETTERS:
        assert name.startswith("get") or name == "isConnected", name


def test_allowlist_and_denylist_disjoint():
    assert not set(READ_ONLY_GETTERS) & DENYLIST


@pytest.mark.parametrize("name", sorted(DENYLIST) + [
    "setDeviceToActive", "setDeviceToIdle", "setPositionControl", "setTorqueControl",
    "setVelocityControl", "setPositionControllerGain", "setVelocityControllerGains",
    "setMotorParameters", "setMotorTorqueLimit", "clearDriverErrors",
])
def test_proxy_refuses_non_getters(name):
    fake = FakeDriver()
    ro = ReadOnlyDriver(fake)
    with pytest.raises(PermissionError):
        getattr(ro, name)
    assert fake.calls == []


def test_proxy_passes_getters():
    fake = FakeDriver()
    ro = ReadOnlyDriver(fake)
    assert ro.getOutputPosition() == (0, 1.0)
    assert fake.calls == ["getOutputPosition"]


def test_proxy_immutable():
    ro = ReadOnlyDriver(FakeDriver())
    with pytest.raises(PermissionError):
        ro.foo = 1


def test_allowlisted_getters_exist_in_the_sdk():
    sdk = json.loads((pathlib.Path(__file__).parent / "data" / "sdk_methods.json").read_text())
    assert [g for g in READ_ONLY_GETTERS if g not in sdk["classes"]["Driver"]] == []
