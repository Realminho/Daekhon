"""Offline CP charge policy, mode-3 routing, SQL completion and 52204 recovery."""
import asyncio
import json
import time
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest

from seer_client.auto_charge import AutoChargeConfig, SeerAutoChargeService
from seer_client.status import SeerStatusService
from seer_client.protocol import ApiNumber
from seer_client.sql_bridge import SqlBridge, SqlBridgeConfig
from test_auto_charge import FakeClient
from test_sql_bridge_tb_amr import FakeCursor
from test_marker_mode_folder_isolation import Vehicle
from mode3_test_helpers import stub_mode3_charger


class Charger:
    def __init__(self, manual=False, current=0):
        self.manual = manual
        self.current = current
        self.calls = []

    def read(self, *args, **kwargs):
        state = {"is_manual": self.manual, "is_auto": not self.manual,
                 "output_current": self.current, "output_voltage": 48,
                 "equipment_status": "IDLE" if not self.current else "RUNNING",
                 "charging_mode": "NOT_CHARGING" if not self.current else "CHARGING"}
        return {"read_success": True, "status": state, "response_json": {"status": state}}

    def send(self, ip, action, **kwargs):
        self.calls.append(action)
        if action == "stop_charge":
            self.current = 0
        elif action == "manual_mode":
            self.manual = True
        elif action == "automatic_mode":
            self.manual = False
        elif action == "start_charge":
            assert self.manual
            self.current = 2
        return {"acknowledged": True, "ret_code": 0, "message": "accepted", "response_json": {}}


def setup(monkeypatch, *, enabled=True, manual=False, current=0, sql_path=""):
    import seer_client.charger_app_manual as app
    import seer_client.webui as web
    c = FakeClient()
    c._station, c._x, c._y = "CP1", 1., 2.
    async def query():
        return c.io.cache.latest
    c.io.query = AsyncMock(side_effect=query)
    cfg = AutoChargeConfig(enabled=enabled, mode="dock_charge", dock_charge_mode="marker_charge_creep",
        charger_ip="192.0.2.41", charge_cp="CP1", low_soc=30, high_soc=80,
        sql_dock_snapshot_path=sql_path)
    s = SeerAutoChargeService(c, cfg)
    c.auto_charge = s
    charger = Charger(manual, current)
    monkeypatch.setattr(app, "send_charger_control", charger.send)
    monkeypatch.setattr(app, "read_charger_app_status", charger.read)
    monkeypatch.setattr(web, "send_charger_control", charger.send)
    monkeypatch.setattr(web, "read_charger_app_status", charger.read)
    monkeypatch.setattr(web.time, "sleep", lambda _: None)
    return c, s, charger


@pytest.mark.asyncio
@pytest.mark.parametrize("docking", [0, 1])
async def test_cp_low_soc_do2_manual_and_start_for_either_sql_bit(monkeypatch, tmp_path, docking):
    path = tmp_path / "sql.json"
    c, s, charger = setup(monkeypatch, sql_path=str(path))
    path.write_text(json.dumps({"sampled_at": time.time(), "connected": True, "online": True,
        "robot_ip": c.robot_ip, "poll_interval_sec": .25,
        "amr_currentP": "CP1", "amr_docking": docking}), encoding="utf-8")
    s._charge_do_state = True  # stale ON cache must not skip the real write
    await s.tick()
    assert (2, True) in c.io.calls
    assert charger.calls == ["stop_charge", "manual_mode", "start_charge"]
    assert c.navigation.calls == []
    assert s._dock_charge_task is None
    assert s._cp_charge_started
    await s.tick()
    assert len(charger.calls) == 3  # no repeated START per poll
    c._battery = 50
    await s.tick()
    assert len(charger.calls) == 3  # active cycle is maintained until High


@pytest.mark.asyncio
async def test_already_charging_at_cp_does_not_stop_and_restart(monkeypatch):
    c, s, charger = setup(monkeypatch, manual=True, current=2)
    c._charging = True
    await c.io.set_do(2, True)
    await s.tick()
    assert charger.calls == []
    assert s._charge_keep_diagnostic["state"] == "CHARGING"


@pytest.mark.asyncio
@pytest.mark.parametrize("soc", [50, 80, 95])
async def test_cp_new_charge_is_soc_gated(monkeypatch, soc):
    c, s, charger = setup(monkeypatch)
    c._battery = soc
    await s.tick()
    assert charger.calls == ([] if soc == 50 else ["stop_charge", "automatic_mode"])
    assert not c.navigation.calls
    if soc >= 80:
        assert (2, False) in c.io.calls


@pytest.mark.asyncio
@pytest.mark.parametrize("guard", ["_emergency", "_blocked", "_external_departure_override"])
async def test_cp_charge_preserves_safety_and_departure_ownership(monkeypatch, guard):
    c, s, charger = setup(monkeypatch)
    setattr(s if guard == "_external_departure_override" else c, guard, True)
    await s.tick()
    assert charger.calls == (["stop_charge", "automatic_mode"] if guard == "_external_departure_override" else [])
    assert (2, True) not in c.io.calls


@pytest.mark.asyncio
async def test_unconfirmed_do2_cannot_start_charger(monkeypatch):
    c, s, charger = setup(monkeypatch)
    c.io.query = AsyncMock(return_value={"DO": [{"id": 2, "status": False, "valid": True}]})
    await s.tick()
    assert charger.calls == []
    assert not s._cp_charge_started
    assert c.io.calls[-1] == (2, False)


@pytest.mark.asyncio
async def test_departure_during_mode_work_prevents_start(monkeypatch):
    import seer_client.charger_app_manual as app
    c, s, charger = setup(monkeypatch)
    def send(ip, action, **kwargs):
        result = charger.send(ip, action, **kwargs)
        if action == "manual_mode":
            s._external_departure_override = True
        return result
    monkeypatch.setattr(app, "send_charger_control", send)
    await s.tick()
    assert "start_charge" not in charger.calls
    assert not s._cp_charge_started
    assert c.io.calls[-1] == (2, False)


@pytest.mark.asyncio
@pytest.mark.parametrize("station,expected_nav", [("LM1", []), ("LM8", ["LM1"])])
async def test_auto_camera_routes_via_landmark_then_uses_mode3(monkeypatch, station, expected_nav, stub_mode3_charger):
    import seer_client.dock_charge as dock
    v = Vehicle()
    v._station = station
    nav = []
    async def goto(name):
        nav.append(name)
        v._station = name
    v.navigation.goto_station = goto
    v.wait_navigation_terminal = AsyncMock(return_value={"target_id": "LM1", "task_status": 4})
    original = dock.run_dock_charge
    options = []
    async def run(vehicle, **opts):
        options.append(opts)
        async def camera(*args, **kwargs):
            return SimpleNamespace(success=True)
        opts['post_charge_target_dz_mm'] = None
        return await original(vehicle, dock_runner=camera, **opts)
    monkeypatch.setattr(dock, "run_dock_charge", run)
    s = SeerAutoChargeService(v, AutoChargeConfig(enabled=True, mode="dock_charge",
        dock_charge_mode="marker", dock_charge_landmark="LM1", low_soc=30, high_soc=80))
    monkeypatch.setattr(s, '_ensure_charger_automatic', AsyncMock())
    v._battery_known=True;v._battery=20.
    v._battery_last_accepted_at=__import__('time').monotonic()
    await s._auto_dock_charge_sequence()
    assert nav == expected_nav
    assert options[0]["dock_mode"] == "marker_charge_creep"
    assert v._dock_charge_status["post_charge_push_commanded_mm"] == 2
    assert s._dock_charge_verified


def test_old_operational_settings_are_migrated_to_mode3(monkeypatch):
    monkeypatch.setenv("SEER_AUTO_CHARGE_MODE", "classic")
    monkeypatch.setenv("SEER_DOCK_CHARGE_DOCK_MODE", "marker")
    cfg = AutoChargeConfig.from_env()
    assert cfg.mode == "dock_charge"
    assert cfg.dock_charge_mode == "marker_charge_creep"
    assert cfg.charge_do == 2


def test_sql_dock_sets_moving_zero_and_complete_one_only_after_full_success(tmp_path):
    bridge = SqlBridge(config_path=tmp_path / "bridge.json", state_provider=lambda _: {},
        command_sender=lambda *_: (True, "ok", "nav"),
        dock_sender=lambda _: (True, "ok", "dock-action"))
    cfg = SqlBridgeConfig(robot_key="seer:1", robot_id="AMR01")
    cursor = FakeCursor()
    row = {"amr_move": 1, "amr_docking": 0, "amr_move_complete": 0, "amr_targetP": "Dock"}
    state = {"online": True, "driving": False, "task_status": 0,
             "current_position": "LM1", "emergency": "NONE", "instant_action_states": []}
    bridge._handle_command(cursor, cfg, state, row)
    assert row["amr_moving"] and not row["amr_move_complete"]
    state["instant_action_states"] = [{"actionId": "dock-action", "actionStatus": "RUNNING",
        "actionResult": "CONTACT_SEATING 1.5/2mm"}]
    bridge._handle_command(cursor, cfg, state, row)
    assert row["amr_moving"] and not row["amr_move_complete"]
    state["instant_action_states"] = [{"actionId": "dock-action", "actionStatus": "FINISHED",
        "actionResult": "dock_charge 완료: charging=true 확인, DO2 ON"}]
    bridge._handle_command(cursor, cfg, state, row)
    assert row["amr_moving"] is False and row["amr_move_complete"] is True
    assert any("amr_moving=0, amr_move_complete=1" in sql for sql, _ in cursor.calls)


@pytest.mark.asyncio
@pytest.mark.parametrize("enabled", [False, True])
async def test_52204_departure_reuses_real_auto_button_stop_then_mode(monkeypatch, enabled):
    import seer_client.webui as web
    c, s, charger = setup(monkeypatch, enabled=enabled, manual=True, current=2)
    c._target_id = "LM8"
    s.note_navigation_departure('LM8')  # A real new request, not a cached failed target.
    c._task_status = 5  # failed CP departure, not a stale completed LM target
    c._charging = True
    c._controller_alarms = {"errors": [{"code": 52204, "desc": "Status is -3. The charging pile is in manual mode"}]}
    c._controller_alarms_at = time.monotonic()
    monkeypatch.setattr(web, "send_charger_control", charger.send)
    monkeypatch.setattr(web, "read_charger_app_status", charger.read)
    monkeypatch.setattr(web.time, "sleep", lambda _: None)
    await s.tick()
    assert charger.calls == ["stop_charge", "automatic_mode"]
    assert not charger.manual and charger.current == 0
    assert c.io.calls[0] == (2, False)
    assert s._charger_manual_error_handled
    await s.tick()
    assert charger.calls == ["stop_charge", "automatic_mode"]
    assert c.navigation.calls == []  # no fabricated retry/completion


@pytest.mark.asyncio
async def test_unrelated_or_stale_alarm_cannot_trigger_mode_change(monkeypatch):
    c, s, charger = setup(monkeypatch, enabled=False)
    c._target_id = "LM8"
    c._controller_alarms = {"errors": [{"code": 52204, "desc": "Status -3 manual"}]}
    c._controller_alarms_at = time.monotonic() - 30
    await s.tick()
    assert charger.calls == []
    c._controller_alarms = {"errors": [{"code": 99999, "desc": "other"}]}
    c._controller_alarms_at = time.monotonic()
    await s.tick()
    assert charger.calls == []


def test_driver_receives_and_clears_alarm_observations():
    c = FakeClient()
    status = SeerStatusService(c)
    alarm = {"errors": [{"code": 52204, "desc": "-3 manual"}], "warnings": []}
    status.apply(ApiNumber.STATUS_ALARM, alarm)
    assert c._controller_alarms["errors"][0]["code"] == 52204
    status.apply(ApiNumber.STATUS_ALARM, {"errors": []})
    assert c._controller_alarms["errors"] == []


@pytest.mark.asyncio
async def test_high_soc_auto_then_new_low_soc_manual_start_without_restore_checkbox(monkeypatch):
    c, s, charger = setup(monkeypatch)
    assert not s.config.charger_auto_restore_enabled
    await s.tick()
    assert charger.calls == ["stop_charge", "manual_mode", "start_charge"]
    c._charging = True
    c._battery = 85
    await s.tick()
    assert charger.calls[-2:] == ["stop_charge", "automatic_mode"]
    assert not charger.manual and charger.current == 0
    assert s._high_soc_restore_done
    assert not s._auto_cycle_active
    count = len(charger.calls)
    await s.tick()
    assert len(charger.calls) == count
    c._charging = False
    c._battery = 50
    await s.tick()
    assert len(charger.calls) == count
    c._battery = 20
    await s.tick()
    assert charger.calls[-3:] == ["stop_charge", "manual_mode", "start_charge"]
    assert charger.manual and charger.current == 2
    assert not s._high_soc_restore_done
    assert c.navigation.calls == []


@pytest.mark.asyncio
async def test_camera_charge_cycle_at_cp_remains_automatic_until_high(monkeypatch):
    c, s, charger = setup(monkeypatch, manual=False, current=2)
    s._auto_cycle_active = True
    s._dock_charge_verified = True
    c._charging = True
    await s.tick()
    assert charger.calls == []
    assert not charger.manual
    c._battery = 85
    await s.tick()
    assert charger.calls == ["stop_charge", "automatic_mode"]
    assert s._high_soc_restore_done


@pytest.mark.asyncio
async def test_high_soc_unverified_auto_is_pending_and_does_not_repeat_each_tick(monkeypatch):
    c, s, charger = setup(monkeypatch, manual=True, current=2)
    c._battery = 85
    request = AsyncMock(side_effect=RuntimeError("physical AUTO not confirmed"))
    monkeypatch.setattr(s, "_request_automatic_charger_mode", request)
    await s.tick()
    assert not s._high_soc_restore_done
    assert (2, False) in c.io.calls
    assert "복귀 실패" in s.decision_reason
    await s.tick()
    assert request.await_count == 1


@pytest.mark.asyncio
async def test_live_manual_alarm_keeps_charging_with_only_a_completed_lm_target(monkeypatch):
    c, s, charger = setup(monkeypatch, manual=False, current=2)
    c._target_id = "LM1"
    c._task_status = 4
    c._controller_alarms = {"errors": [{"code": 52204, "desc": "manual -3"}]}
    c._controller_alarms_at = time.monotonic()
    s._auto_cycle_active = True
    s._dock_charge_verified = True
    c._charging = True
    await s.tick()
    assert charger.calls == []
    assert s._dock_charge_verified and s._auto_cycle_active
    assert (2, False) not in c.io.calls


@pytest.mark.asyncio
@pytest.mark.parametrize("station", ["LM1", "LM8"])
async def test_real_camera3_flow_with_registered_charger_starts_manual_charge(monkeypatch, station):
    import seer_client.dock_charge as dock
    import seer_client.charger_app_manual as app
    v = Vehicle()
    v._station = station
    v._battery_known, v._battery, v._task_status = True, 20., 4
    v.robot_ip = "192.0.2.40"
    v.is_connected = lambda: True
    charger = Charger(manual=False)
    monkeypatch.setattr(app, "send_charger_control", charger.send)
    monkeypatch.setattr(app, 'read_charger_app_status', charger.read)
    async def goto(name):
        v._station = name
    v.navigation.goto_station = goto
    v.wait_navigation_terminal = AsyncMock(return_value={"target_id": "LM1", "task_status": 4})
    original = dock.run_dock_charge
    async def run(vehicle, **opts):
        async def camera(*args, **kwargs):
            return SimpleNamespace(success=True)
        opts['post_charge_target_dz_mm'] = None
        return await original(vehicle, dock_runner=camera, **opts)
    monkeypatch.setattr(dock, "run_dock_charge", run)
    s = SeerAutoChargeService(v, AutoChargeConfig(enabled=True, mode="dock_charge",
        dock_charge_mode="marker_charge_creep", charger_ip="192.0.2.41", low_soc=30, high_soc=80))
    v.auto_charge = s
    s._auto_cycle_active = True
    s.start = lambda: None
    await s._auto_dock_charge_sequence()
    assert charger.calls == ['stop_charge', 'manual_mode', 'start_charge']
    assert charger.manual
    assert v._dock_charge_status["post_charge_push_commanded_mm"] == 2
    assert v._dock_charge_status["state"] == "success"
