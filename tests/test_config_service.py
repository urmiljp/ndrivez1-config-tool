"""Config tool driver service against the fake driver: nothing is written without a confirmation."""
import json

import pytest

from config_tool.driver.vendor_tables import CONTROLLER_STATE_NAMES, DENYLIST
from config_tool import profiles
from tests.fake_driver import FakeConnector, FakeDriver, write_passed_probes
from config_tool.service import MAX_COMM_FAILURES, NO_IDLE_ALERT, PLAN_TTL_S, DriverService, UserError
from tests.test_calibrate import Clock


class Rig:
    def __init__(self, tmp_path, connect=True, data_dir=None, **fake):
        self.clock = Clock()
        self.drv = FakeDriver(clock=self.clock, **fake)
        self.connector = FakeConnector(self.drv)
        self.estops = 0
        self.heartbeat = 0.0
        self.stopping = False
        self.during = lambda: None  # runs whenever a long operation yields
        self.s = DriverService(self.connector, clock=self.clock, sleep=self.clock.sleep,
                               estop_count=lambda: self.estops, heartbeat_age=lambda: self.heartbeat,
                               stop_requested=lambda: self.stopping, pump=lambda: self.during(),
                               user_dir=tmp_path / "user", data_dir=data_dir,
                               behaviour_path=write_passed_probes(tmp_path))
        if connect:
            self.s.connect()

    def calls(self):
        return [c[0] for c in self.drv.calls]

    def run(self, action, params=None, typed=""):
        plan = self.s.plan(action, params)
        self.s.confirm(plan["plan_id"], typed)
        self.s.run_pending()
        return self.s.last_result

    def tick(self, seconds=1.0, step=0.05):
        for _ in range(int(seconds / step)):
            self.clock.sleep(step)
            self.s.tick()


@pytest.fixture
def rig(tmp_path):
    return Rig(tmp_path)


GAIN = {"values": {"position_gain": {"pos_gain": 25.0}}}
NEW_NODE = {"node_id": 5}


# -- reading --------------------------------------------------------------------
def test_connecting_and_monitoring_write_nothing(rig):
    rig.tick()
    assert rig.calls() == [] and rig.s.state()["differs"] == []


@pytest.mark.parametrize("port, node", [("/dev/sda", None), ("/dev/ttyACM0; rm", None),
                                        ("/dev/ttyACM0", 500), ("/dev/ttyACM0", "0")])
def test_connect_rejects_bad_input(tmp_path, port, node):
    r = Rig(tmp_path, connect=False)
    with pytest.raises(UserError):
        r.s.connect(port, node)
    assert r.connector.open_count == 0


def test_connect_refuses_a_mismatched_sdk(tmp_path):
    r = Rig(tmp_path, connect=False)
    r.connector.sdk_version = "0.1.10-beta"
    with pytest.raises(UserError, match="README"):
        r.s.connect()
    assert r.connector.open_count == 0


def test_failed_first_read_closes_the_interface(tmp_path):
    r = Rig(tmp_path, connect=False)
    r.drv.fail["getFirmwareVersion"] = 2
    with pytest.raises(UserError, match="TIMEOUT"):
        r.s.connect()
    assert not r.s.connected and r.connector.close_count == 1


def test_disconnect_idles_before_closing(rig):
    rig.s.disconnect()
    assert rig.calls() == ["setDeviceToIdle"] and rig.connector.close_count == 1


def test_repeated_read_failures_disconnect(rig):
    rig.drv.fail["getErrorCode"] = 2
    rig.s.tick()
    assert "TIMEOUT" in rig.s.state()["comm_error"]
    for _ in range(MAX_COMM_FAILURES):
        rig.s.tick()
    assert not rig.s.connected
    assert "lost the driver" in rig.s.state()["last_result"]["message"]


def test_turn_counter_follows_full_turns_both_ways(rig):
    rig.s.tick()
    for direction in (1, -1):
        rig.s.reset_turns()
        for _ in range(36):
            rig.drv.turn(direction * 10.0)
            rig.s.tick()
        assert rig.s.turns_deg == pytest.approx(direction * 360.0, abs=0.1)


def test_estop_sends_idle(rig):
    rig.estops += 1
    rig.s.tick()
    assert rig.calls() == ["setDeviceToIdle"]


def test_unconfirmed_idle_raises_the_alert(rig):
    rig.drv.fail["setDeviceToIdle"] = 2
    assert not rig.s.idle()
    assert rig.s.state()["alert"] == NO_IDLE_ALERT and rig.calls() == ["setDeviceToIdle"] * 3
    rig.drv.fail.clear()
    assert rig.s.idle() and rig.s.alert is None


# -- confirmation ----------------------------------------------------------------
def test_planning_writes_nothing(rig):
    for action, params in (("apply", GAIN), ("save", None), ("erase", None), ("calibrate", None),
                           ("node_id", NEW_NODE)):
        rig.s.plan(action, params)
    assert rig.calls() == []


def test_a_confirmation_works_once(rig):
    plan = rig.s.plan("apply", GAIN)
    rig.s.confirm(plan["plan_id"])
    rig.s.run_pending()
    with pytest.raises(UserError):
        rig.s.confirm(plan["plan_id"])
    rig.s.run_pending()
    assert rig.calls() == ["setPositionControllerGain"]


def test_a_newer_plan_replaces_the_older_one(rig):
    old = rig.s.plan("apply", GAIN)
    rig.s.plan("save")
    with pytest.raises(UserError):
        rig.s.confirm(old["plan_id"])


@pytest.mark.parametrize("spoil", [
    lambda r: r.clock.sleep(PLAN_TTL_S + 1),
    lambda r: setattr(r, "estops", r.estops + 1),
    lambda r: r.s.idle(),
    lambda r: r.s.disconnect(),
])
def test_stale_confirmations_are_refused(rig, spoil):
    plan = rig.s.plan("apply", GAIN)
    spoil(rig)
    with pytest.raises(UserError):
        rig.s.confirm(plan["plan_id"])
    rig.s.run_pending()
    assert "setPositionControllerGain" not in rig.calls()


def test_estop_between_confirm_and_execution_cancels(rig):
    plan = rig.s.plan("calibrate")
    rig.s.confirm(plan["plan_id"], "GO")
    rig.estops += 1
    rig.s.tick()
    rig.s.run_pending()
    assert set(rig.calls()) == {"setDeviceToIdle"}


@pytest.mark.parametrize("action, word", [("erase", "ERASE"), ("calibrate", "GO"), ("node_id", "CHANGE")])
def test_typed_word_is_required(rig, action, word):
    plan = rig.s.plan(action, NEW_NODE)
    assert plan["confirm_word"] == word
    for wrong in ("", word.lower(), "yes"):
        with pytest.raises(UserError):
            rig.s.confirm(plan["plan_id"], wrong)
    assert rig.calls() == []
    rig.s.confirm(plan["plan_id"], word)


def test_unknown_action_is_refused(rig):
    for action in ("emergencyStop", "setNodeId", "flash"):
        with pytest.raises(UserError):
            rig.s.plan(action)


def test_no_writes_on_other_firmware(tmp_path):
    r = Rig(tmp_path, connect=False)
    r.drv.getFirmwareVersion = lambda: (0, 0, 3, 6)
    r.s.connect()
    for action in ("apply", "save", "erase", "calibrate", "node_id"):
        with pytest.raises(UserError):
            r.s.plan(action, {**GAIN, **NEW_NODE})
    with pytest.raises(UserError):
        r.s.clear_errors()
    assert r.calls() == []


# -- apply -------------------------------------------------------------------------
def test_apply_writes_only_what_changed_and_never_saves(rig):
    values = {"position_gain": {"pos_gain": 25.0}, "gearbox": {"ratio": 1.0}}
    plan = rig.s.plan("apply", {"values": values})
    assert plan["calls"] == ["setPositionControllerGain(25.0)"]
    rig.s.confirm(plan["plan_id"])
    rig.s.run_pending()
    assert rig.s.last_result["ok"] and rig.calls() == ["setPositionControllerGain"]
    assert rig.s.state()["differs"] == ["position_gain"]


def test_apply_profile_restores_the_profile(tmp_path):
    r = Rig(tmp_path, configured=False)
    assert r.run("apply", {"use_profile": True})["ok"]
    assert r.s.state()["differs"] == []
    assert not DENYLIST & set(r.calls())


@pytest.mark.parametrize("values, message", [
    ({"position_gain": {"pos_gain": 9000}}, "at most"),
    ({"calibration": {"voltage_v": 3.0, "current_a": 20.0}}, "above the current limit"),
    ({"startup": {"index_search": False, "encoder_matching": False, "closed_loop": True}}, "never energize"),
    ({"setNodeId": {"id": 3}}, "unknown setting group"),
    ({"position_gain": {"pos_gain": 100.0}}, "already has"),
    ({}, "no values"),
])
def test_apply_rejects_bad_values(rig, values, message):
    with pytest.raises(UserError, match=message):
        rig.s.plan("apply", {"values": values})
    assert rig.calls() == []


def test_apply_stops_when_a_value_does_not_stick(rig):
    rig.drv.setPositionControllerGain = lambda value: 0  # accepted but ignored
    values = {"position_gain": {"pos_gain": 25.0}, "velocity_gains": {"vel_gain": 0.03, "vel_integrator_gain": 0.0}}
    result = rig.run("apply", {"values": values})
    assert not result["ok"] and "read back" in result["message"]
    assert "setVelocityControllerGains" not in rig.calls()


def test_apply_refuses_if_the_driver_changed_meanwhile(rig):
    plan = rig.s.plan("apply", GAIN)
    rig.drv.ram["position_gain"] = [40.0]
    rig.s.confirm(plan["plan_id"])
    rig.s.run_pending()
    assert not rig.s.last_result["ok"] and "setPositionControllerGain" not in rig.calls()


def test_apply_refuses_an_active_driver(rig):
    rig.drv.state = 8
    result = rig.run("apply", GAIN)
    assert not result["ok"] and "setPositionControllerGain" not in rig.calls()


# -- node ID ----------------------------------------------------------------------
def change_node(rig):
    return rig.run("node_id", NEW_NODE, typed="CHANGE")


def test_node_id_change_reconnects_reads_back_and_does_not_save(rig):
    result = change_node(rig)
    assert result["ok"] and "not saved" in result["message"]
    assert rig.drv.calls == [("setNodeId", 5)]
    assert rig.s.state()["info"]["node"] == 5 and rig.s.unsaved
    assert rig.connector.open_count == 2 and rig.connector.close_count == 1
    assert rig.drv.eeprom_node == 0


def test_saving_keeps_the_new_node_id(rig):
    change_node(rig)
    assert rig.run("save")["ok"]
    assert rig.drv.eeprom_node == 5 and rig.s.info["node"] == 5 and not rig.s.unsaved


def test_save_reports_a_node_id_that_did_not_persist(rig):
    change_node(rig)
    rig.drv.saveConfigurations = lambda: 0  # claims success, stores nothing
    result = rig.run("save")
    assert not result["ok"] and "node ID is 0, not 5" in result["message"]


@pytest.mark.parametrize("node, message", [(-1, "whole number"), (128, "whole number"), (5.5, "whole number"),
                                           ("5", "whole number"), (True, "whole number"),
                                           (None, "whole number"), (0, "already has")])
def test_bad_node_ids_are_rejected(rig, node, message):
    with pytest.raises(UserError, match=message):
        rig.s.plan("node_id", {"node_id": node})
    assert rig.calls() == []


def test_node_id_change_is_refused_on_an_active_driver(rig):
    rig.drv.state = 8
    with pytest.raises(UserError, match="not idle"):
        rig.s.plan("node_id", NEW_NODE)
    assert rig.calls() == []


def test_a_timeout_reply_is_accepted_when_the_new_id_reads_back(rig):
    original = rig.drv.setNodeId
    rig.drv.setNodeId = lambda node: original(node) or 2  # changes, but the reply is lost
    assert change_node(rig)["ok"] and rig.s.info["node"] == 5


def test_a_refused_node_id_leaves_the_old_connection(rig):
    rig.drv.fail["setNodeId"] = 6
    result = change_node(rig)
    assert not result["ok"] and "still answers as node 0" in result["message"]
    assert rig.s.connected and rig.s.info["node"] == 0 and not rig.s.unsaved
    assert "saveConfigurations" not in rig.calls()


def test_a_driver_that_vanishes_after_the_change_is_reported(rig):
    original = rig.drv.setNodeId

    def vanish(node):
        status = original(node)
        rig.drv.node = 99  # answers to neither the new nor the old ID
        return status

    rig.drv.setNodeId = vanish
    result = change_node(rig)
    assert not result["ok"] and "power-cycle" in result["message"]
    assert not rig.s.connected and rig.s.alert is None
    assert rig.connector.open_count - 1 > 1  # it kept trying before giving up


def test_settings_lost_in_the_node_id_reconnect_are_reported(rig):
    assert rig.run("apply", GAIN)["ok"]
    original = rig.drv.setNodeId

    def forgetful(node):
        rig.drv.ram["position_gain"] = [100.0]
        return original(node)

    rig.drv.setNodeId = forgetful
    result = change_node(rig)
    assert not result["ok"] and "position_gain" in result["message"]
    assert rig.s.info["node"] == 5 and rig.s.unsaved


# -- save and erase ---------------------------------------------------------------
def test_save_reboots_reconnects_and_verifies(rig):
    rig.run("apply", GAIN)
    result = rig.run("save")
    assert result["ok"], result
    assert rig.calls()[-2:] == ["saveConfigurations", "rebootDriver"]
    assert rig.connector.open_count == 2 and rig.s.settings["position_gain"]["pos_gain"] == 25.0


def test_save_reports_settings_that_did_not_persist(rig):
    rig.run("apply", GAIN)
    rig.drv.saveConfigurations = lambda: 0  # claims success, stores nothing
    result = rig.run("save")
    assert not result["ok"] and "position_gain" in result["message"]


@pytest.mark.parametrize("spoil, message", [
    (lambda r: setattr(r.drv, "error", 21), "error 21"),
    (lambda r: setattr(r.drv, "state", 8), "not idle"),
    (lambda r: r.drv.ram.update(startup=[False, False, True]), "energize"),
    (lambda r: setattr(r.s, "calibration_failed", True), "did not pass"),
])
def test_save_is_blocked(rig, spoil, message):
    spoil(rig)
    with pytest.raises(UserError, match=message):
        rig.s.plan("save")
    assert rig.calls() == []


def test_erase_restores_factory_settings(rig):
    result = rig.run("erase", typed="ERASE")
    assert result["ok"] and rig.calls() == ["eraseConfigurations", "rebootDriver"]
    assert rig.s.settings["motor"]["pole_pairs"] == 20


# -- calibration -----------------------------------------------------------------
def test_calibration_passes_and_is_not_saved(rig):
    result = rig.run("calibrate", typed="GO")
    assert result["ok"], result
    assert rig.calls() == ["runCalibrationSequence", "setDeviceToIdle"]
    assert rig.s.save_blockers() == []


def test_calibration_needs_the_profile_applied_first(tmp_path):
    r = Rig(tmp_path, configured=False)
    with pytest.raises(UserError, match="apply the profile first"):
        r.s.plan("calibrate")
    assert r.calls() == []


def test_failed_calibration_blocks_save_even_after_clearing_the_error(rig):
    rig.drv.calibration_error = 21
    assert not rig.run("calibrate", typed="GO")["ok"]
    rig.s.clear_errors()
    with pytest.raises(UserError, match="did not pass"):
        rig.s.plan("save")
    assert "saveConfigurations" not in rig.calls()


@pytest.mark.parametrize("interrupt, message", [
    (lambda r: setattr(r, "estops", r.estops + 1), "E-STOP"),
    (lambda r: setattr(r, "heartbeat", 5.0), "browser"),
    (lambda r: setattr(r, "stopping", True), "shutting down"),
])
def test_calibration_is_interrupted(rig, interrupt, message):
    rig.during = lambda: interrupt(rig) if rig.drv.state != 1 else None
    result = rig.run("calibrate", typed="GO")
    assert not result["ok"] and message in result["message"]
    assert "setDeviceToIdle" in rig.calls() and rig.drv.state == 1


def test_estop_during_preflight_never_starts_the_motor(rig):
    rig.during = lambda: setattr(rig, "estops", 1)
    result = rig.run("calibrate", typed="GO")
    assert not result["ok"] and "runCalibrationSequence" not in rig.calls()


# -- profiles ----------------------------------------------------------------------
def test_import_selects_the_new_profile_and_writes_nothing(rig):
    data = dict(profiles.load_builtin().data, name="Second motor")
    assert rig.s.import_profile(profiles.dumps(data))["id"] == "second_motor"
    assert rig.s.state()["profile_id"] == "second_motor" and rig.calls() == []
    with pytest.raises(UserError, match="rejected"):
        rig.s.import_profile("{}")


def test_driver_settings_export_as_a_valid_profile(rig):
    rig.run("apply", GAIN)
    file = rig.s.export_driver("bench tune")
    data = profiles.parse(file["text"])
    assert file["filename"] == "bench_tune.json" and data["settings"]["position_gain"] == {"pos_gain": 25.0}
    assert data["settings"]["current_filter"] == {"value": 1.0}


# -- what the page shows -------------------------------------------------------------
def test_second_profile_can_be_selected(tmp_path):
    data = dict(profiles.load_builtin().data, name="Second motor")
    (tmp_path / "user").mkdir()
    (tmp_path / "user" / "second.json").write_text(json.dumps(data))
    r = Rig(tmp_path)
    r.s.select_profile("second")
    assert r.s.state()["profile_id"] == "second" and r.calls() == []
    with pytest.raises(UserError, match="unknown"):
        r.s.select_profile("third")


def test_calibration_shows_the_live_state_and_error_names(rig):
    seen = set()

    def look():
        t = rig.s.telemetry
        if rig.s.busy == "calibrate" and "state" in t:
            seen.add((t["state"], t["state_name"]))
            assert rig.drv.state == 1 or "pos_deg" not in t  # no frozen angle

    rig.drv.calibration_error = 21
    rig.during = look
    rig.run("calibrate", typed="GO")
    assert {(state, CONTROLLER_STATE_NAMES.get(state, f"STATE_{state}")) for state, _ in seen} == seen
    assert {(4, "MOTOR_CALIBRATION"), (7, "ENCODER_CALIBRATION")} <= seen


def test_calibrate_blockers_are_published(tmp_path):
    r = Rig(tmp_path, configured=False)
    assert "apply the profile first" in r.s.state()["blockers"]["calibrate"][0]
    r.run("apply", {"use_profile": True})
    assert r.s.state()["blockers"]["calibrate"] == []


def test_a_new_connection_starts_without_old_messages(rig):
    rig.run("apply", GAIN)
    rig.s.motion_info = {"stopped": "E-STOP"}
    rig.s.disconnect()
    rig.s.connect()
    state = rig.s.state()
    assert state["last_result"] is None and "stopped" not in state["motion"]


# -- next step ---------------------------------------------------------------------
def advice(rig):
    step = rig.s.state()["next_step"]
    return step and (step["text"], step["tab"])


def test_the_next_step_leads_from_connect_to_activate(tmp_path):
    r = Rig(tmp_path, connect=False, configured=False, data_dir=tmp_path / "data")
    assert advice(r) == ("Choose the serial port and press Connect.", None)
    r.s.connect()
    assert advice(r)[0].startswith("Apply the profile.") and advice(r)[1] == "settings"
    assert r.run("apply", {"use_profile": True})["ok"]
    assert advice(r) == ("Calibrate the motor.", "calibration")
    assert r.run("calibrate", typed="GO")["ok"]
    assert advice(r)[0].startswith("Save to EEPROM") and advice(r)[1] == "settings"
    assert r.run("save")["ok"]
    assert advice(r) == ("Press Activate.", "motion")
    assert r.run("activate", typed="GO")["ok"]
    assert advice(r)[0].startswith("Send a command.")


def test_the_next_step_follows_faults_and_locks(tmp_path):
    r = Rig(tmp_path, calibrated=True, data_dir=tmp_path / "data")
    r.drv.error = 12
    r.s.tick()
    assert advice(r) == ("Press Clear errors.", "calibration")
    r.drv.error = 0
    r.s.tick()
    r.s.allowed = set()
    assert advice(r) == ("Motion is locked until the safety probes pass.", "motion")
    r.s.alert = NO_IDLE_ALERT
    assert advice(r) is None


def test_the_next_step_mentions_differences_that_do_not_block(tmp_path):
    r = Rig(tmp_path, calibrated=True, data_dir=tmp_path / "data")
    r.run("apply", GAIN)
    assert advice(r)[0].startswith("Save to EEPROM")
    r.s.disconnect()
    r.s.connect()  # a new connection does not know what is unsaved
    assert advice(r) == ("Press Activate. Setting groups that differ from the profile: 1.", "motion")


def test_enabling_a_brake_resistor_is_pointed_out(tmp_path):
    r = Rig(tmp_path, configured=False)
    warnings = r.s.plan("apply", {"use_profile": True})["warnings"]
    assert any("brake resistor of 2 Ω" in w for w in warnings)
    r = Rig(tmp_path)
    off = {"brake_resistor": {"enabled": False, "resistance_ohm": 2.0}}
    assert not any("brake resistor" in w for w in r.s.plan("apply", {"values": off})["warnings"])
