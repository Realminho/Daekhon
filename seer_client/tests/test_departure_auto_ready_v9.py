"""v9 departure ordering, external rejected commands, and DO5 recovery."""
import asyncio
import time
from unittest.mock import AsyncMock
import pytest
from seer_client.navigation import SeerNavigationService
from seer_client.status import SeerStatusService
from test_cp_auto_charge_policy import setup
from test_charger_alarm_departure_only import prime_charging, ALARM


@pytest.mark.asyncio
@pytest.mark.parametrize("kind", ["station", "pose", "route", "free"])
async def test_actual_move_waits_for_verified_auto_even_without_alarm(monkeypatch, kind):
    c, s, charger = setup(monkeypatch, enabled=False, manual=True, current=2)
    prime_charging(c, s)
    c._controller_alarms = {"errors": []}
    async def send(*args, **kw):
        assert charger.calls == ["stop_charge", "automatic_mode"]
        assert not charger.manual and charger.current == 0
        assert (2, False) in c.io.calls
        return {"ret_code": 0}
    c.send_command = AsyncMock(side_effect=send)
    nav = SeerNavigationService(c)
    if kind == "station": await nav.goto_station("LM8")
    elif kind == "pose": await nav.goto_pose(4., 2., 0.)  # unnamed coordinate request
    elif kind == "route": await nav.goto_route(["CP1", "LM8", "CP1"])
    else: await nav.free_nav(4., 2., 0.)
    await s.tick()
    assert c.send_command.await_count == 1
    assert charger.calls == ["stop_charge", "automatic_mode"]
    assert not s._auto_cycle_active and not s._cp_charge_started


@pytest.mark.asyncio
async def test_no_move_is_sent_when_physical_auto_verification_fails(monkeypatch):
    c, s, charger = setup(monkeypatch, manual=True, current=2)
    prime_charging(c, s)
    s._request_automatic_charger_mode = AsyncMock(side_effect=RuntimeError("AUTO readback failed"))
    c.send_command = AsyncMock()
    with pytest.raises(RuntimeError, match="AUTO readback failed"):
        await SeerNavigationService(c).goto_station("LM8")
    assert not c.send_command.await_count and not s._charger_departure_auto_ready


@pytest.mark.asyncio
async def test_sql_prepares_auto_before_next_tick_and_releases_do5_with_alarm_still_present(monkeypatch):
    c, s, charger = setup(monkeypatch, enabled=False, manual=True, current=2)
    prime_charging(c, s)
    await s.prepare_external_departure()
    assert charger.calls == ["stop_charge", "automatic_mode"]
    assert (5, False) not in c.io.calls  # charging feedback has not fallen yet
    c._charging = False
    await s.tick()
    assert c._controller_alarms == ALARM
    assert (5, False) in c.io.calls
    await s.tick()
    assert charger.calls == ["stop_charge", "automatic_mode"]


@pytest.mark.asyncio
@pytest.mark.parametrize("status", [2, 5, 6])
async def test_external_new_failed_target_is_captured_on_fresh_task_update(monkeypatch, status):
    c, s, charger = setup(monkeypatch, enabled=False, manual=True, current=2)
    prime_charging(c, s)
    SeerStatusService(c)._apply_task({"task_status": status, "target_id": "LM8"})
    assert s._charger_cp_departure_requested
    await s.tick()
    assert charger.calls == ["stop_charge", "automatic_mode"]


@pytest.mark.asyncio
async def test_same_old_failed_target_and_first_unknown_target_do_not_interrupt_charge(monkeypatch):
    c, s, charger = setup(monkeypatch, enabled=False, manual=True, current=2)
    prime_charging(c, s)
    status = SeerStatusService(c)
    status._apply_task({"task_status": 5, "target_id": "LM1"})
    await s.tick()
    c._target_id = ""
    status._apply_task({"task_status": 5, "target_id": "LM9"})
    await s.tick()
    assert charger.calls == [] and (2, False) not in c.io.calls


@pytest.mark.asyncio
async def test_concurrent_sql_prepare_and_navigation_use_one_stop_auto_sequence(monkeypatch):
    c, s, charger = setup(monkeypatch, enabled=False, manual=True, current=2)
    prime_charging(c, s)
    await asyncio.gather(s.prepare_external_departure(), s.prepare_navigation_departure("LM8"))
    assert charger.calls == ["stop_charge", "automatic_mode"]

