"""Probe scripts against the fake driver: confirmation first, cleanup always."""
import functools
import json

import pytest

from tests.fake_driver import FakeConnector, FakeDriver
from config_tool.safety import motion_lock
from tests.test_calibrate import Clock
from config_tool.probes import probe_activation, probe_common, probe_comms_loss, probe_torque_cap
from config_tool.driver.calibrate_driver import DEFAULT_EXPECT, Abort

ENERGIZING = {"setDeviceToActive", "setTorqueControl"}


class Bench:
    def __init__(self, tmp_path, driver_class=FakeDriver, answers=None, previous=None):
        self.clock = Clock()
        self.drv = driver_class(clock=self.clock, calibrated=True)
        self.answers = answers or (lambda prompt: "go")
        self.probe = probe_common.Probe(
            FakeConnector(self.drv), "/dev/ttyACM0", DEFAULT_EXPECT, tmp_path / "snap.json", self.ask,
            lambda *_: None, self.clock, self.clock.sleep, previous=previous)
        self.probe.open()

    def ask(self, prompt):
        if "Turn the rotor" in prompt:
            self.drv.turn(30.0)
        return self.answers(prompt)

    def calls(self):
        return [c[0] for c in self.drv.calls]


class Args:
    verify = False


def test_activation_probe_passes_when_the_new_setpoint_holds(tmp_path):
    bench = Bench(tmp_path)
    result = probe_activation.body(bench.probe, Args)
    assert result["passed"] and result["max_jump_deg"] < 1.0 and result["old_setpoint_offset_deg"] == pytest.approx(30)
    assert bench.drv.state == 1 and bench.drv.ram["motor"][2] == 10.0


class StaleSetpoint(FakeDriver):
    """Ignores setpoints after the first one, so activation runs back to the old target."""

    def setPositionControl(self, angle, dps):
        if any(c[0] == "setPositionControl" for c in self.calls):
            return self._write("setPositionControl", angle, dps)
        return super().setPositionControl(angle, dps)


def test_activation_probe_fails_on_a_jump_and_ends_idle(tmp_path):
    bench = Bench(tmp_path, StaleSetpoint)
    result = probe_activation.body(bench.probe, Args)
    assert result["passed"] is False
    assert bench.drv.state == 1 and bench.drv.ram["motor"][2] == 10.0


@pytest.mark.parametrize("module", [probe_activation, probe_comms_loss, probe_torque_cap])
def test_nothing_energizes_without_a_typed_go(tmp_path, module):
    bench = Bench(tmp_path, answers=lambda prompt: "yes")
    with pytest.raises(Abort, match="not confirmed"):
        module.body(bench.probe, Args)
    assert bench.calls() == []


def test_comms_loss_reports_persisting_commands(tmp_path):
    bench = Bench(tmp_path)
    result = probe_comms_loss.body(bench.probe, Args)
    assert result["passed"] and result["commands_persist"]
    assert result["closed"]["torque"]["still_active"]
    assert bench.drv.state == 1 and not bench.probe.snapshot_path.exists()


class IgnoresSpeedLimit(FakeDriver):
    def setTorqueControl(self, torque, dps):
        status = super().setTorqueControl(torque, dps)
        self.vel_override = 200.0
        return status


def test_comms_loss_never_goes_silent_if_the_speed_limit_is_ignored(tmp_path):
    bench = Bench(tmp_path, IgnoresSpeedLimit)
    sleeps = []
    original = bench.probe.sleep
    bench.probe.sleep = lambda s: (sleeps.append(s), original(s))
    with pytest.raises(Abort, match="over speed"):
        probe_comms_loss.body(bench.probe, Args)
    assert sleeps.count(probe_comms_loss.QUIET_S) == 1, "only the position silence happened"
    bench.probe.stop()  # what run_probe does on any abort
    assert bench.drv.state == 1 and bench.drv.ram["motor"][2] == 10.0


class SelfIdling(FakeDriver):
    """Goes idle when nothing has been asked of it for 1.5 s."""

    def _advance(self):
        if self.state == 8 and self.clock() - self._t > 1.5:
            self.state = 1
        super()._advance()


def test_comms_loss_reports_a_driver_that_stops_by_itself(tmp_path):
    bench = Bench(tmp_path, SelfIdling)
    result = probe_comms_loss.body(bench.probe, Args)
    assert result["passed"] and result["commands_persist"] is False
    assert "setTorqueControl" not in bench.calls()


def test_torque_cap_needs_a_power_cycle_to_pass(tmp_path):
    bench = Bench(tmp_path)
    first = probe_torque_cap.body(bench.probe, Args)
    assert first["passed"] is None and first["calibration_survived"]
    assert bench.drv.ram["motor"][2] == pytest.approx(3.48) and bench.drv.state == 1
    assert "saveConfigurations" not in bench.calls()

    verify = type("A", (), {"verify": True})
    yes = Bench(tmp_path, answers=lambda prompt: "yes", previous=first)
    yes.drv.ram["motor"][2] = first["cap_a"]  # still capped: it persisted, or no power cycle
    assert probe_torque_cap.body(yes.probe, verify)["passed"] is False
    yes.drv.rebootDriver()
    done = probe_torque_cap.body(yes.probe, verify)
    assert done["passed"] and done["persisted"] is False and not yes.probe.snapshot_path.exists()


@pytest.fixture
def harness(tmp_path, monkeypatch):
    drv = FakeDriver(calibrated=True)
    monkeypatch.setattr(probe_common, "make_connector", lambda options: FakeConnector(drv))
    monkeypatch.setattr(probe_common, "data_dir", lambda options: tmp_path / "data")
    monkeypatch.setattr(motion_lock, "RECORD_PATH", tmp_path / "docs" / "driver_behaviour.json")
    monkeypatch.setattr("builtins.input", lambda prompt="": "go")
    monkeypatch.setattr(probe_common.signal, "signal", lambda *_: None)
    return drv, tmp_path


def test_interrupting_a_probe_idles_and_restores(harness):
    drv, tmp_path = harness

    def body(probe, args):
        probe.activate()
        raise KeyboardInterrupt

    assert probe_common.run_probe("activation", "plan", body, ["--go"]) == 1
    assert drv.state == 1 and drv.ram["motor"][2] == 10.0
    assert not (tmp_path / "data" / "motion_snapshot.json").exists()


def test_interrupting_while_the_link_is_closed_reconnects_to_idle(harness):
    drv, tmp_path = harness

    def body(probe, args):
        probe.activate()
        probe.close()
        raise KeyboardInterrupt

    assert probe_common.run_probe("comms_loss", "plan", body, ["--go"]) == 1
    assert drv.state == 1 and drv.ram["motor"][2] == 10.0
    assert not (tmp_path / "data" / "motion_snapshot.json").exists()


def test_a_crash_in_a_probe_still_idles_and_restores(harness):
    drv, _ = harness

    def body(probe, args):
        probe.activate()
        raise ZeroDivisionError

    with pytest.raises(ZeroDivisionError):
        probe_common.run_probe("activation", "plan", body, ["--go"])
    assert drv.state == 1 and drv.ram["motor"][2] == 10.0


def test_an_aborted_activation_probe_ends_idle_and_restored(tmp_path):
    bench = Bench(tmp_path, answers=lambda prompt: "go")
    bench.drv.turn = lambda degrees: None  # nobody turns the rotor
    result = probe_activation.body(bench.probe, Args)
    assert "old setpoint" in result["aborted"] and result["setpoint_energized"] is False
    assert bench.drv.state == 1 and bench.drv.ram["motor"][2] == 10.0 and not bench.probe.energized
    assert "setDeviceToActive" not in bench.calls()


class ArmsOnSetpoint(FakeDriver):
    """A position command alone energizes the driver. Records the current limit at each one."""

    def setPositionControl(self, angle, dps):
        self.limits_seen = [*getattr(self, "limits_seen", []), self.ram["motor"][2]]
        status = super().setPositionControl(angle, dps)
        self.state = 8
        return status


def test_activation_probe_caps_current_and_idles_when_a_setpoint_energizes(tmp_path):
    bench = Bench(tmp_path, ArmsOnSetpoint)
    states_at_turn = []
    original = bench.drv.turn

    def turn(degrees):
        states_at_turn.append((bench.drv.state, bench.drv.ram["motor"][2]))
        original(degrees)

    bench.drv.turn = turn
    result = probe_activation.body(bench.probe, Args)
    assert result["setpoint_energized"] is True and result["state_after_idle_setpoint"] == 8
    assert bench.drv.limits_seen == [pytest.approx(3.48)] * 2, "never commanded at the full limit"
    assert states_at_turn == [(1, 10.0)], "idle and restored before hands touch the rotor"
    assert result["passed"] and bench.drv.state == 1 and bench.drv.ram["motor"][2] == 10.0


@pytest.mark.parametrize("stage", ["setpoint", "turn"])
def test_activation_probe_cleans_up_after_a_failure(harness, monkeypatch, stage):
    drv, tmp_path = harness

    def ask(prompt):
        if stage == "turn" and "Turn the rotor" in prompt:
            drv.setDeviceToActive()  # something else energizes it while hands are on the rotor
        return "go"

    # Probe binds input() as a default argument, so pass the answers in explicitly.
    monkeypatch.setattr(probe_common, "Probe", functools.partial(probe_common.Probe, ask=ask))
    if stage == "setpoint":
        drv.fail["setPositionControl"] = 1
    assert probe_common.run_probe("activation", "plan", probe_activation.body, ["--go"]) != 0
    assert drv.state == 1 and drv.ram["motor"][2] == 10.0
    assert not (tmp_path / "data" / "motion_snapshot.json").exists()


def test_without_go_nothing_is_opened(harness):
    drv, _ = harness
    assert probe_common.run_probe("activation", "plan", None, []) == 0
    assert drv.calls == []


def test_records_say_where_they_came_from(tmp_path):
    path = tmp_path / "driver_behaviour.json"
    probe_common.save_record(path, "activation", {"passed": True}, "0.3.3", "fake")
    probe_common.save_record(path, "torque_cap", {"passed": True}, "0.3.3", "hardware")
    data = json.loads(path.read_text())
    assert data["source"] == "hardware" and list(data["probes"]) == ["torque_cap"], "fake results are dropped"
    data["persistence_reviewed"] = True
    path.write_text(json.dumps(data))
    probe_common.save_record(path, "comms_loss", {"passed": True}, "0.3.3", "hardware")
    assert motion_lock.load(path)["persistence_reviewed"] is False and path.with_suffix(".md").exists()


def test_a_probe_uses_the_limits_of_its_preset(harness):
    seen = []

    def body(probe, args):
        seen.append(probe.limits)
        return {"passed": True}

    assert probe_common.run_probe("activation", "plan", body, ["--go"]) == 0
    assert (seen[0].max_vel_dps, seen[0].max_torque_nm) == (1300.0, 0.08)
