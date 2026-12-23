"""v11 regressions for missed CP departures and stale charger AUTO proof."""
import time
from unittest.mock import AsyncMock
import pytest
from seer_client.navigation import SeerNavigationService
from seer_client.status import SeerStatusService
from seer_client.protocol import ApiNumber, ApiPort
from test_cp_auto_charge_policy import setup
from test_charger_alarm_departure_only import prime_charging, ALARM


@pytest.mark.asyncio
async def test_new_move_rechecks_cached_auto_after_charger_changed_to_manual(monkeypatch):
    c, s, charger = setup(monkeypatch, enabled=False, manual=True, current=2)
    prime_charging(c, s)
    s._charger_departure_auto_ready = True  # An earlier departure verified AUTO.
    c.send_command = AsyncMock(return_value={"ret_code": 0})
    await SeerNavigationService(c).goto_station("LM8")
    assert charger.calls == ["stop_charge", "automatic_mode"]
    assert not charger.manual and not charger.current
    assert c.send_command.await_count == 1


@pytest.mark.asyncio
async def test_same_target_new_task_id_is_detected_even_when_first_state_is_failed(monkeypatch):
    c, s, charger = setup(monkeypatch, enabled=False, manual=True, current=2)
    prime_charging(c, s)
    c._target_id, c._controller_task_id = "LM8", "old-request"
    c._controller_alarms = {"errors": [52204]}  # Firmware may omit the description.
    status = SeerStatusService(c)
    status._apply_task({"target_id": "LM8", "task_id": "new-request", "task_status": 5})
    await s.tick()
    assert s._charger_cp_departure_requested
    assert charger.calls == ["stop_charge", "automatic_mode"]

@pytest.mark.asyncio
@pytest.mark.parametrize("case", ["same-id", "first-id", "cp-target", "camera-active"])
async def test_task_identity_observation_does_not_interrupt_existing_charge(monkeypatch, case):
    c, s, charger = setup(monkeypatch, enabled=False, manual=True, current=2)
    prime_charging(c, s)
    c._controller_task_id = "" if case == "first-id" else "old"
    c._dock_charge_in_progress = case == "camera-active"
    target = "CP1" if case == "cp-target" else "LM1"
    task_id = "old" if case == "same-id" else "new"
    SeerStatusService(c)._apply_task({"target_id": target, "task_id": task_id, "task_status": 5})
    await s.tick()
    assert not s._charger_cp_departure_requested
    assert charger.calls == [] and (2, False) not in c.io.calls


@pytest.mark.asyncio
async def test_numeric_alarm_without_departure_is_deferred_even_if_restore_enabled(monkeypatch):
    from dataclasses import replace
    c, s, charger = setup(monkeypatch, enabled=False, manual=True, current=2)
    prime_charging(c, s, kind="manual_camera")
    s.config = replace(s.config, charger_auto_restore_enabled=True)
    s._charger_restore_armed = True
    c._controller_alarms = {"errors": [52204]}
    c._charging = False
    c.io.cache.latest["DO"][0]["status"] = False
    for seq in range(1, 5):
        c._charging_status_seq = seq
        c._charging_status_at = time.monotonic()
        await s.tick()
    assert s._charger_manual_alarm_deferred and charger.calls == []


@pytest.mark.asyncio
async def test_unavailable_live_readback_blocks_new_move_despite_cached_auto(monkeypatch):
    import seer_client.charger_app_manual as app
    c, s, charger = setup(monkeypatch, enabled=False, manual=True, current=2)
    prime_charging(c, s)
    s._charger_departure_auto_ready = True
    monkeypatch.setattr(app, "read_charger_app_status", lambda *a, **kw: {"read_success": False})
    c.send_command = AsyncMock()
    with pytest.raises(RuntimeError, match="19106"):
        await SeerNavigationService(c).goto_station("LM8")
    assert not c.send_command.await_count and not s._charger_departure_auto_ready


@pytest.mark.asyncio
async def test_still_auto_is_read_without_repeated_stop_commands(monkeypatch):
    c, s, charger = setup(monkeypatch, enabled=False, manual=True, current=2)
    prime_charging(c, s)
    s.note_navigation_departure("LM8")
    await s.tick()
    for _ in range(4):
        await s.tick()
    s._charger_departure_mode_checked_at = time.monotonic() - 3
    await s.tick()
    assert charger.calls == ["stop_charge", "automatic_mode"]
    assert s._charger_departure_readback["is_manual"] is False


@pytest.mark.asyncio
async def test_detailed_task_query_finds_same_target_new_id_and_is_rate_limited(monkeypatch):
    c, s, charger = setup(monkeypatch, enabled=False, manual=True, current=2)
    prime_charging(c, s)
    c._target_id, c._controller_task_id = "LM8", "old"
    c._status = "Stopped"
    c._physical_emergency = c._driver_emergency = c._soft_emergency = False
    c._motor_flag = c._robot_model_loaded = True
    requests = []
    async def request(api, body):
        requests.append(api)
        if api == ApiNumber.STATUS_ALL1:
            return {"blocked": False, "target_id": "LM8", "task_status": 5, "task_id": "", "errors": [52204]}
        assert api == ApiNumber.STATUS_TASK
        return {"target_id": "LM8", "task_id": "new", "task_status": 5}
    c._ports = {ApiPort.STATE: type("Connection", (), {"request": staticmethod(request)})()}
    status = SeerStatusService(c)
    await status.poll_once()
    await status.poll_once()
    assert requests.count(ApiNumber.STATUS_TASK) == 1
    await s.tick()
    assert charger.calls == ["stop_charge", "automatic_mode"]
    assert s.charger_departure_diagnostic["source"] == "controller-new-task-id"


@pytest.mark.asyncio
async def test_new_camera_session_drops_old_departure_then_next_move_restores_auto(monkeypatch):
    from test_mode3_manual_charge_v10 import context, run
    c, s, charger = context(monkeypatch)
    s._charger_cp_departure_requested = s._charger_departure_auto_ready = s._charger_manual_error_handled = True
    s._charger_departure_target = "old-failed-target"
    await run(c)
    c._controller_alarms, c._controller_alarms_at = ALARM, time.monotonic()
    completed = list(charger.calls)
    await s.tick()
    assert charger.manual and charger.calls == completed
    assert not s._charger_cp_departure_requested and not s._charger_departure_auto_ready
    c.send_command = AsyncMock(return_value={"ret_code": 0})
    await SeerNavigationService(c).goto_station("LM8")
    assert charger.calls == completed + ["stop_charge", "automatic_mode"]
    assert not charger.manual and c.send_command.await_count == 1


def test_departure_source_and_physical_readback_are_saved_in_status_cache(monkeypatch, tmp_path):
    import json
    from seer_client.status import write_controller_status_cache
    c, s, charger = setup(monkeypatch, enabled=False)
    s.note_navigation_departure("LM8", source="controller-new-task-id")
    s._charger_departure_readback = {"is_manual": False, "output_current": 0.}
    path = tmp_path / "status.json"
    write_controller_status_cache(path, c)
    payload = json.loads(path.read_text(encoding="utf-8"))
    assert payload["charger_departure_diagnostic"]["target"] == "LM8"
    assert payload["charger_departure_diagnostic"]["source"] == "controller-new-task-id"
    assert payload["charger_departure_diagnostic"]["readback"]["is_manual"] is False



@pytest.mark.asyncio
async def test_handled_error_rechecks_physical_mode_instead_of_skipping_forever(monkeypatch):
    c, s, charger = setup(monkeypatch, enabled=False, manual=True, current=2)
    prime_charging(c, s)
    s.note_navigation_departure("LM8")
    await s.tick()
    assert charger.calls == ["stop_charge", "automatic_mode"]
    charger.manual, charger.current = True, 2
    s._charger_departure_mode_checked_at = time.monotonic() - 3
    await s.tick()
    assert charger.calls == ["stop_charge", "automatic_mode"] * 2
    assert not charger.manual and not charger.current


@pytest.mark.asyncio
async def test_missing_task_group_is_polled_even_if_block_group_is_present(monkeypatch):
    c, s, charger = setup(monkeypatch, enabled=False, manual=True, current=2)
    prime_charging(c, s)
    c._robot_model_loaded = True
    c._physical_emergency = c._driver_emergency = c._soft_emergency = False
    c._motor_flag = True
    c._status = 'Stopped'
    requests = []
    async def request(api, body):
        requests.append(api)
        if api == ApiNumber.STATUS_ALL1:
            return {"blocked": False, "errors": [52204]}
        if api == ApiNumber.STATUS_TASK:
            return {"target_id": "LM8", "task_status": 5}
        if api == ApiNumber.STATUS_BLOCK:
            return {"blocked": False}
        raise AssertionError(f"unexpected {api}")
    c._ports = {ApiPort.STATE: type("Connection", (), {"request": staticmethod(request)})()}
    await SeerStatusService(c).poll_once()
    assert ApiNumber.STATUS_TASK in requests
    await s.tick()
    assert charger.calls == ["stop_charge", "automatic_mode"]


@pytest.mark.asyncio
async def test_recorded_departure_survives_unknown_vda_until_auto_is_prepared(monkeypatch):
    c, s, charger = setup(monkeypatch, enabled=False, manual=True)
    prime_charging(c, s)
    s.note_navigation_departure("LM8")
    c._vda_position_provider = lambda: None
    c._charging = False
    s._dock_latched = s._dock_charge_verified = s._manual_dock_charge_signal_armed = False
    await s.tick()
    assert s._charger_cp_departure_requested
    assert charger.calls == ["stop_charge", "automatic_mode"]

