"""Motion on the fake driver: temporary limits, every stop trigger, and the cleanup order."""
import dataclasses
import json
import math
import pathlib
from contextlib import contextmanager

import pytest

from config_tool import motion
from tests.fake_driver import FakeConnector
from config_tool.service import NO_IDLE_ALERT, UserError
from config_tool.safety import motion_lock
from config_tool.safety.limits import LIMITS, kt_nm_per_amp
from config_tool.safety.watchdog import Watchdog
from tests.test_config_service import Rig
from config_tool.driver.calibrate_driver import Abort

ACTIVATION = ["setMotorParameters", "setPositionControl", "setDeviceToActive"]
STOP = ["setDeviceToIdle", "setMotorParameters", "setPositionControllerGain", "setVelocityControllerGains"]


class MotionRig(Rig):
    def __init__(self, tmp_path, **fake):
        fake.setdefault("calibrated", True)
        super().__init__(tmp_path, data_dir=tmp_path / "data", **fake)

    def activate(self):
        result = self.run("activate", typed="GO")
        assert result["ok"], result
        self.drv.calls.clear()
        return result

    def assert_stopped_and_restored(self):
        assert self.calls()[: len(STOP)] == STOP, self.calls()
        assert self.s.motion is None and self.drv.state == 1
        assert self.drv.ram["motor"] == [7, 360, 10.0] and not self.s.snapshot_path.exists()
        assert not self.s.restore_pending


@pytest.fixture
def rig(tmp_path):
    return MotionRig(tmp_path)


# -- activation ------------------------------------------------------------------
def test_activation_limits_first_holds_then_energizes(rig):
    position = rig.drv.pos_deg
    assert rig.run("activate", typed="GO")["ok"]
    assert rig.calls() == ACTIVATION
    motor, hold = rig.drv.calls[0], rig.drv.calls[1]
    assert motor[1:3] == (7, 360) and motor[3] * kt_nm_per_amp(360) <= LIMITS.max_torque_nm
    assert motor[3] == pytest.approx(3.48)
    assert rig.drv.ram["velocity_gains"] == [0.0314, 0.0784], "the tuned gains stay"
    assert hold[1:] == (pytest.approx(position), LIMITS.hold_vel_dps)
    assert rig.s.state()["active"] and rig.s.snapshot_path.exists()


def test_activation_needs_the_typed_go(rig):
    plan = rig.s.plan("activate")
    assert plan["confirm_word"] == "GO" and plan["calls"][-1] == "setDeviceToActive()"
    with pytest.raises(UserError):
        rig.s.confirm(plan["plan_id"], "")
    rig.s.run_pending()
    assert rig.calls() == []


@pytest.mark.parametrize("spoil, message", [
    (lambda r: setattr(r.drv, "calibrated", False), "calibrate"),
    (lambda r: setattr(r.drv, "encoder_ready", False), "calibrate"),
    (lambda r: setattr(r.drv, "error", 21), "error 21"),
    (lambda r: setattr(r.drv, "state", 8), "not idle"),
    (lambda r: r.drv.ram.update(motor=[7, 360, 25.0]), "apply the profile first"),
    (lambda r: setattr(r.s, "calibration_failed", True), "did not pass"),
])
def test_activation_blockers(rig, spoil, message):
    spoil(rig)
    rig.s._slow_at = float("-inf")
    with pytest.raises(UserError, match=message):
        rig.s.plan("activate")
    assert rig.calls() == []


def test_bus_voltage_outside_the_profile_stops_activation(rig):
    rig.drv.bus_v = 12.5
    result = rig.run("activate", typed="GO")
    assert not result["ok"] and "setDeviceToActive" not in rig.calls() and "setMotorParameters" not in rig.calls()


def jump(r):
    def activate():
        r.drv.calls.append(("setDeviceToActive",))
        r.drv.state, r.drv.pos_deg = 8, r.drv.pos_deg + 40.0
        r.drv.target["pos"] = r.drv.pos_deg
        return 0
    r.drv.setDeviceToActive = activate


@pytest.mark.parametrize("break_it, message, energized", [
    (jump, "on activation", True),
    (lambda r: setattr(r.drv, "setDeviceToActive", lambda: 0), "did not stay in closed loop", False),
    (lambda r: setattr(r.drv, "setMotorParameters", lambda *a: 0), "read back", False),
    (lambda r: r.drv.fail.update(setPositionControl=1), "RETURN_ERROR", False),
])
def test_failed_activation_ends_idle_and_restored(rig, break_it, message, energized):
    break_it(rig)
    result = rig.run("activate", typed="GO")
    assert not result["ok"] and message in result["message"], result
    assert ("setDeviceToActive" in rig.calls()) == energized or not energized
    assert "setDeviceToIdle" in rig.calls() and rig.drv.state == 1 and rig.s.motion is None
    assert rig.drv.ram["motor"][2] == 10.0


def test_a_current_limit_that_clears_calibration_never_energizes(rig):
    original = rig.drv.setMotorParameters

    def clearing(*args):
        rig.drv.calibrated = False
        return original(*args)

    rig.drv.setMotorParameters = clearing
    result = rig.run("activate", typed="GO")
    assert not result["ok"] and "cleared the calibration" in result["message"]
    assert "setDeviceToActive" not in rig.calls() and rig.drv.ram["motor"][2] == 10.0


def test_velocity_modes_use_the_stiff_integrator_and_others_get_the_original_back(rig):
    rig.activate()
    rig.s.allowed = {"position", "velocity", "torque"}
    for mode, params, integrator in (
            ("velocity", {"velocity": 30.0}, 3.0),
            ("position", {"angle": rig.drv.pos_deg, "speed": 30.0}, 0.0784),
            ("velocity_ramp", {"velocity": 30.0, "ramp": 90.0}, 3.0),
            ("torque", {"torque": 0.01, "speed": 1300.0}, 0.0784)):
        rig.s.motion_command(mode, params)
        assert rig.drv.ram["velocity_gains"] == pytest.approx([0.0314, integrator], rel=1e-3), mode
    rig.s.motion_command("velocity", {"velocity": 30.0})
    rig.s.idle("test")
    assert rig.drv.ram["velocity_gains"] == [0.0314, 0.0784]


def test_no_command_is_sent_to_a_driver_that_went_idle(rig):
    rig.activate()
    rig.s.allowed = {"position"}
    rig.drv.state = 1  # the driver stopped by itself, before the next poll
    with pytest.raises(UserError, match="left closed-loop"):
        rig.s.motion_command("position", {"angle": rig.drv.pos_deg, "speed": 30.0})
    assert "setPositionControl" not in rig.calls()
    rig.assert_stopped_and_restored()


def test_estop_during_activation_never_energizes(rig):
    original = rig.drv.setPositionControl

    def press(*args):
        rig.estops += 1
        return original(*args)

    rig.drv.setPositionControl = press
    result = rig.run("activate", typed="GO")
    assert not result["ok"] and "E-STOP" in result["message"] and "setDeviceToActive" not in rig.calls()


# -- stopping ------------------------------------------------------------------------
def test_a_healthy_session_keeps_running(rig):
    rig.activate()
    rig.tick(5.0)
    assert rig.s.motion is not None and rig.calls() == []


@pytest.mark.parametrize("trigger, reason", [
    (lambda r: setattr(r.drv, "error", 3), "driver error 3"),
    (lambda r: r.drv.fail.update(getOutputVelocity=2), "a read failed"),
    (lambda r: setattr(r.drv, "state", 1), "left closed-loop"),
    (lambda r: setattr(r.drv, "vel_override", 1700.0), "over speed"),  # the preset allows 1300
    (lambda r: setattr(r.drv, "vel_override", math.nan), "finite"),
    (lambda r: setattr(r.drv, "torque_override", -0.2), "over torque"),
    (lambda r: setattr(r.drv, "temp_c", 75.0), "temperature"),
    (lambda r: setattr(r.drv, "bus_v", 12.0), "bus voltage"),
    (lambda r: setattr(r, "heartbeat", 3.0), "browser"),
])
def test_every_trigger_idles_then_restores(rig, trigger, reason):
    rig.activate()
    trigger(rig)
    rig.tick(1.0)
    rig.assert_stopped_and_restored()
    assert reason in rig.s.motion_info["stopped"]


def test_estop_idles_within_one_poll(rig):
    rig.activate()
    rig.estops += 1
    rig.s.tick()
    rig.assert_stopped_and_restored()


def test_missed_deadlines_stop_the_motor(rig):
    rig.activate()
    for _ in range(LIMITS.max_missed + 1):
        rig.clock.sleep(LIMITS.period_s * 3)
        rig.s.tick()
    rig.assert_stopped_and_restored()
    assert "missed deadlines" in rig.s.motion_info["stopped"]


@pytest.mark.parametrize("stop", [lambda s: s.disconnect(), lambda s: s.shutdown()])
def test_closing_goes_idle_then_restore_then_close(tmp_path, stop):
    rig = MotionRig(tmp_path)

    class Recording(FakeConnector):
        @contextmanager
        def __call__(self, port, node):
            with FakeConnector.__call__(self, port, node) as opened:
                yield opened
            self.drv.calls.append(("close",))

    rig.s.disconnect()
    rig.s.connector = Recording(rig.drv)
    rig.s.connect()
    rig.activate()
    stop(rig.s)
    assert rig.calls() == [*STOP, "close"]


def test_unconfirmed_idle_keeps_trying_and_keeps_the_cap(rig):
    rig.activate()
    rig.drv.fail["setDeviceToIdle"] = 2
    rig.estops += 1
    rig.s.tick()
    assert rig.s.alert == NO_IDLE_ALERT and rig.s.state()["active"]
    assert set(rig.calls()) == {"setDeviceToIdle"}, "the cap must not be lifted while possibly energized"
    with pytest.raises(UserError):
        rig.s.motion_command("velocity", {"velocity": 10})
    before = len(rig.calls())
    rig.tick(0.2)
    assert len(rig.calls()) > before
    rig.drv.fail.clear()
    rig.drv.calls.clear()
    rig.s.tick()
    rig.assert_stopped_and_restored()
    assert rig.s.alert is None


def test_disconnect_is_refused_while_idle_cannot_be_confirmed(rig):
    rig.activate()
    rig.drv.fail["setDeviceToIdle"] = 2
    with pytest.raises(UserError, match="DISCONNECT THE BATTERY"):
        rig.s.disconnect()
    assert rig.s.connected and rig.s.motion is not None and rig.connector.close_count == 0
    rig.drv.fail.clear()
    rig.drv.calls.clear()
    rig.s.disconnect()
    rig.assert_stopped_and_restored()


def test_shutdown_reports_an_unconfirmed_idle_and_keeps_the_record(rig):
    rig.activate()
    rig.drv.fail["setDeviceToIdle"] = 2
    assert rig.s.shutdown() is False
    assert rig.s.motion is None and rig.connector.close_count == 1
    assert rig.s.snapshot_path.exists() and "setMotorParameters" not in rig.calls()


@pytest.mark.parametrize("stop", ["estop", "idle"])
def test_a_manual_stop_is_shown_as_stopped(rig, stop):
    rig.activate()
    if stop == "estop":
        rig.estops += 1
        rig.s.tick()
    else:
        rig.s.idle("requested")
    assert rig.s.state()["motion"]["stopped"]


# -- the temporary limits can never be saved --------------------------------------
@pytest.mark.parametrize("action", ["apply", "save", "erase", "calibrate", "activate", "restore"])
def test_nothing_else_can_be_planned_while_active(rig, action):
    rig.activate()
    with pytest.raises(UserError, match="stop the motion"):
        rig.s.plan(action, {"values": {"position_gain": {"pos_gain": 30.0}}})
    for call in (rig.s.clear_errors, lambda: rig.s.select_profile(rig.s.profile_id)):
        with pytest.raises(UserError):
            call()
    assert rig.calls() == []


def test_failed_restore_blocks_writes_until_restored(rig):
    rig.activate()
    rig.drv.fail["setPositionControllerGain"] = 1
    rig.s.idle()
    assert rig.s.restore_pending and rig.s.state()["motion"]["restore_pending"]
    rig.drv.fail.clear()
    for action in ("apply", "save", "erase", "calibrate", "activate"):
        with pytest.raises(UserError, match="restore"):
            rig.s.plan(action, {"values": {"position_gain": {"pos_gain": 30.0}}})
    assert rig.run("restore")["ok"]
    assert not rig.s.restore_pending and rig.drv.ram["motor"][2] == 10.0
    rig.s.plan("save")


def test_restore_refuses_a_driver_that_is_not_idle(rig, tmp_path):
    motion.write_snapshot(tmp_path / "snap.json", {k: rig.s.settings[k] for k in motion.SNAPSHOT_GROUPS})
    rig.drv.state = 8
    with pytest.raises(Abort, match="not idle"):
        motion.restore_snapshot(rig.drv, tmp_path / "snap.json", lambda *_: None, rig.clock, rig.clock.sleep)
    assert rig.calls() == [] and (tmp_path / "snap.json").exists()


def test_record_survives_a_crash_and_is_cleared_once_the_driver_is_original(rig):
    rig.activate()
    rig.drv.rebootDriver()  # as after a power cycle: RAM limits are gone
    rig.s._close()
    rig.s.motion = None
    assert rig.s.snapshot_path.exists()
    rig.s.connect()
    assert not rig.s.snapshot_path.exists()


def test_an_existing_record_is_never_overwritten(tmp_path):
    motion.write_snapshot(tmp_path / "snap.json", {"a": 1})
    with pytest.raises(Abort):
        motion.write_snapshot(tmp_path / "snap.json", {"a": 2})
    assert json.loads((tmp_path / "snap.json").read_text()) == {"a": 1}


# -- commands ---------------------------------------------------------------------
HUGE = {"speed": 1e9, "velocity": 1e9, "ramp": 1e9, "accel": 1e9, "decel": 1e9, "jerk": 1e9, "torque": 1e9}


@pytest.mark.parametrize("sign", [1, -1])
def test_the_motion_layer_still_clamps_a_far_position(sign):
    _, args, notes = motion.build_command("position", {"angle": sign * 1e9, "speed": 30.0}, 100.0)
    assert args[0] == 100.0 + sign * LIMITS.max_move_deg and notes


@pytest.mark.parametrize("mode", list(motion.MODES))
@pytest.mark.parametrize("sign", [1, -1])
def test_commands_are_clamped_in_every_mode(rig, mode, sign):
    rig.activate()
    position = rig.drv.pos_deg
    spec = motion.MODES[mode]
    reply = rig.s.motion_command(mode, {k: 180.0 if k == "angle" else sign * HUGE[k] for k in spec.params})
    name, *args = rig.drv.calls[-1]
    assert name == spec.setter and reply["notes"]
    for key, value in zip(spec.params, args):
        lo, hi = motion.bounds(key, motion.mode_limits(spec, rig.s.motion.limits), position)
        assert lo - 1e-9 <= value <= hi + 1e-9
    if "torque" in spec.params:
        assert abs(args[0]) == LIMITS.max_torque_nm


@pytest.mark.parametrize("mode, params", [
    ("velocity", {"velocity": math.nan}), ("velocity", {"velocity": math.inf}), ("velocity", {"velocity": "10"}),
    ("velocity", {"velocity": True}), ("velocity", {}), ("torque", {"torque": 0.01}),
    ("position", {"angle": 1, "speed": 1, "extra": 1}), ("emergencyStop", {}),
])
def test_bad_commands_send_nothing_and_do_not_stop(rig, mode, params):
    rig.activate()
    with pytest.raises(UserError):
        rig.s.motion_command(mode, params)
    assert rig.calls() == [] and rig.s.motion is not None


def test_commands_are_refused_when_not_active(rig):
    with pytest.raises(UserError, match="not active"):
        rig.s.motion_command("velocity", {"velocity": 10})
    assert rig.calls() == []


def test_a_failing_command_stops_the_motor(rig):
    rig.activate()
    rig.drv.fail["setVelocityControl"] = 1
    with pytest.raises(UserError, match="motion stopped"):
        rig.s.motion_command("velocity", {"velocity": 10})
    assert rig.s.motion is None and rig.drv.state == 1


def test_the_boundary_check_refuses_rather_than_adjusts():
    with pytest.raises(Abort):
        motion.check_call("setTorqueControl", [1.0, 10.0], LIMITS)
    with pytest.raises(Abort):
        motion.check_call("setVelocityControl", [math.nan], LIMITS)


def test_cap_never_raises_a_lower_limit():
    assert motion.cap_current_a({"kv": 360, "current_limit_a": 2.0}) == 2.0


# -- probe gate -----------------------------------------------------------------------
def record(**comms):
    probes = {name: {"passed": True} for name in motion_lock.PROBES}
    probes["comms_loss"].update(comms)
    return {"source": "hardware", "firmware": "0.3.3", "probes": probes}


@pytest.mark.parametrize("data, allowed", [
    ({}, set()),
    ({**record(commands_persist=False), "source": "fake"}, set()),
    ({**record(commands_persist=False), "firmware": "0.3.6"}, set()),
    ({**record(), "probes": {"activation": {"passed": True}}}, set()),
    (record(commands_persist=True), {"position"}),
    (record(), {"position"}),
    ({**record(commands_persist=True), "persistence_reviewed": True}, {"position", "velocity", "torque"}),
    (record(commands_persist=False), {"position", "velocity", "torque"}),
])
def test_what_the_probe_record_unlocks(data, allowed):
    assert motion_lock.gate(data, "0.3.3")[0] == allowed


def test_motion_stays_locked_until_the_probes_pass(tmp_path):
    rig = MotionRig(tmp_path, connect=False)
    rig.s.behaviour_path = tmp_path / "behaviour.json"
    rig.s.connect()
    with pytest.raises(UserError, match="probe_activation"):
        rig.s.plan("activate")
    rig.s.behaviour_path.write_text(json.dumps(record(commands_persist=True)))
    rig.s.disconnect()
    rig.drv.calls.clear()
    rig.s.connect()  # the record is read on connecting
    rig.activate()
    with pytest.raises(UserError, match="locked"):
        rig.s.motion_command("torque", {"torque": 0.01, "speed": 10})
    assert rig.calls() == []
    rig.s.motion_command("position", {"angle": rig.drv.pos_deg + 10, "speed": 30})


def test_missing_probe_record_file_unlocks_nothing(tmp_path):
    assert motion_lock.load(tmp_path / "nope.json") == {}
    (tmp_path / "bad.json").write_text("[1")
    assert motion_lock.load(tmp_path / "bad.json") == {}


# -- watchdog debouncing --------------------------------------------------------------
def test_a_single_noisy_sample_does_not_trip():
    watchdog = Watchdog(dataclasses.replace(LIMITS), (13.0, 17.0), 0.0)
    good = {"error": 0, "state": 8, "vel_dps": 0.0, "torque_nm": 0.0}
    fast = {**good, "vel_dps": 1000.0}
    samples = [fast, fast, good, fast, fast, good]
    assert all(watchdog.check(s, 0.05 * (i + 1)) is None for i, s in enumerate(samples))


def test_a_dead_link_during_motion_keeps_retrying_without_flooding_the_log(tmp_path):
    rig = MotionRig(tmp_path)
    rig.activate()
    rig.drv.fail.update(setDeviceToIdle=2, getErrorCode=2)
    rig.tick(0.5)
    lines, idles = len(rig.s.log_lines), rig.calls().count("setDeviceToIdle")
    rig.tick(1.0)
    assert len(rig.s.log_lines) == lines and rig.calls().count("setDeviceToIdle") > idles
    assert rig.s.alert == NO_IDLE_ALERT and rig.s.state()["active"]
    rig.drv.fail.clear()
    rig.tick(0.2)
    assert rig.s.alert is None and not rig.s.state()["active"] and not rig.s.snapshot_path.exists()


# -- the typed angle -------------------------------------------------------------------
@pytest.mark.parametrize("position, typed, target", [
    (73554.0, 90.0, 73530.0),  # the real case: every small number used to become "present - 360"
    (73554.0, 114.0, 73554.0), (73554.0, 270.0, 73710.0), (73554.0, 0.0, 73440.0), (73554.0, 360.0, 73440.0),
    (-284.0, 90.0, -270.0), (359.0, 1.0, 361.0), (721.0, 359.0, 719.0), (0.0, 180.0, -180.0),
])
def test_an_angle_becomes_the_nearest_position_that_reads_it(position, typed, target):
    assert motion.angle_target(typed, position) == pytest.approx(target)


@pytest.mark.parametrize("mode", ["position", "trapezoidal", "scurve"])
def test_a_typed_angle_never_turns_more_than_half_a_turn(rig, mode):
    rig.drv.pos_deg = 73554.0
    rig.activate()
    params = {key: 90.0 for key in motion.MODES[mode].params}
    rig.s.motion_command(mode, params)
    sent = next(c for c in rig.drv.calls if c[0] == motion.MODES[mode].setter)
    assert sent[1] == pytest.approx(73530.0, abs=0.5)
    assert "to 90° (turns -24" in rig.s.motion_info["command"] and rig.s.motion_info["notes"] == []


@pytest.mark.parametrize("angle", [-1.0, 360.5, 4009.0, math.nan, "90", None])
def test_an_angle_outside_one_turn_is_refused_and_nothing_moves(rig, angle):
    rig.activate()
    with pytest.raises(UserError, match="Angle"):
        rig.s.motion_command("position", {"angle": angle, "speed": 30.0})
    assert rig.calls() == [] and rig.s.motion is not None


def test_temporary_limits_are_never_exported(rig):
    rig.activate()
    with pytest.raises(UserError, match="stop the motion"):
        rig.s.export_driver("while active")
    rig.drv.fail["setMotorParameters"] = 2  # the restore after idle fails
    rig.s.idle()
    assert rig.s.restore_pending
    with pytest.raises(UserError, match="restore the temporary"):
        rig.s.export_driver("before the restore")


def test_the_probe_record_stays_where_the_probes_wrote_it():
    """A wrong path would silently lock motion, or read another record."""
    root = pathlib.Path(__file__).resolve().parents[1]
    assert motion_lock.RECORD_PATH == root / "docs" / "driver_behaviour.json"
