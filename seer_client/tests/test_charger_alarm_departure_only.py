"""v5 regression: keep charging on 52204; recover on actual CP departure."""
import asyncio
from dataclasses import replace
import time
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest

from seer_client.dock_charge import run_dock_charge
from mode3_test_helpers import legacy_distance_dock
run_dock_charge = legacy_distance_dock(run_dock_charge)
from seer_client.navigation import SeerNavigationService
from test_cp_auto_charge_policy import setup


ALARM = {'errors': [{'code': 52204, 'desc': 'Charger status error! Status is -3. The charging pile is in manual mode'}]}


def prime_charging(c, s, *, kind='camera', task_status=4):
    c._charging = True
    c._task_status = task_status
    c._target_id = 'LM1'  # The completed approach may remain in the controller.
    c._controller_alarms = ALARM
    c._controller_alarms_at = time.monotonic()
    c.io.cache.latest = {'DO': [{'id': 2, 'status': True, 'valid': True},
                              {'id': 5, 'status': True, 'valid': True}]}
    s._auto_cycle_active = True
    s._charge_do_state = s._dock_signal_state = True
    s._dock_latched = True
    s._dock_reference_pose_native = (1., 2., 0.)
    if kind == 'camera':
        s._dock_charge_verified = True
    elif kind == 'cp':
        s._cp_charge_started = True
    else:
        s._manual_dock_charge_signal_armed = True


@pytest.mark.asyncio
@pytest.mark.parametrize('enabled', [False, True])
@pytest.mark.parametrize('kind', ['camera', 'cp', 'manual_camera'])
@pytest.mark.parametrize('status', [4, 5, 6])
async def test_live_alarm_preserves_charging_without_new_departure(monkeypatch, enabled, kind, status):
    c, s, charger = setup(monkeypatch, enabled=enabled, manual=True, current=2)
    prime_charging(c, s, kind=kind, task_status=status)
    for _ in range(3):
        await s.tick()
    assert charger.calls == []
    assert charger.manual and charger.current == 2
    assert (2, False) not in c.io.calls
    assert (5, False) not in c.io.calls
    assert c._controller_alarms == ALARM
    assert not s._charger_departure_recovery_hold
    assert not c.navigation.calls


@pytest.mark.asyncio
@pytest.mark.parametrize('kind', ['camera', 'cp', 'manual_camera'])
async def test_high_soc_still_runs_stop_then_auto_even_while_alarm_is_present(monkeypatch, kind):
    c, s, charger = setup(monkeypatch, manual=True, current=2)
    prime_charging(c, s, kind=kind)
    c._battery = 85
    await s.tick()
    await s.tick()
    assert charger.calls == ['stop_charge', 'automatic_mode']
    assert not charger.manual and charger.current == 0
    assert (2, False) in c.io.calls
    assert s._high_soc_restore_done
    assert c._controller_alarms == ALARM  # No fabricated clear operation.


@pytest.mark.asyncio
async def test_completed_real_manual_camera3_charge_is_not_restarted_by_supervisor(monkeypatch):
    c, s, charger = setup(monkeypatch, manual=False)
    s.start = lambda: None
    c._charging_status_seq = 0
    c.read_imu_heading_rad = AsyncMock(return_value=0.)
    c.send_command = AsyncMock(return_value={'ret_code': 0})
    steps = []

    async def move(mm, speed, **kwargs):
        steps.append(mm)
        c._x += mm / 1000
        if len(steps) >= 3:
            c._charging = True
            c._charging_status_seq += 1
            c._controller_alarms = ALARM
            c._controller_alarms_at = time.monotonic()
            charger.manual, charger.current = True, 2
        # Reproduce the supervisor polling during the real shared contact flow.
        await s.tick()

    c.move_straight_imu_mm = move
    async def camera(*args, **kwargs):
        return SimpleNamespace(success=True)

    await run_dock_charge(c, camera_only=True, dock_mode='marker_charge_creep',
                          dock_runner=camera, charging_timeout_s=2)
    completed_calls = list(c.io.calls)
    completed_charger_calls = list(charger.calls)
    assert s._manual_dock_charge_signal_armed
    assert c._dock_charge_status['state'] == 'success'
    assert c._dock_charge_status['post_charge_push_commanded_mm'] == 2
    for _ in range(3):
        await s.tick()
    assert c.io.calls == completed_calls
    assert charger.calls == completed_charger_calls == ['stop_charge', 'manual_mode', 'start_charge']
    assert charger.current == 2 and charger.manual
    assert not c.navigation.calls


@pytest.mark.asyncio
async def test_alarm_does_not_cancel_in_progress_camera_without_departure(monkeypatch):
    c, s, charger = setup(monkeypatch, manual=True)
    c._dock_charge_in_progress = True
    c._controller_alarms = ALARM
    c._controller_alarms_at = time.monotonic()
    stopped = asyncio.Event()
    async def camera():
        try:
            await asyncio.Event().wait()
        finally:
            stopped.set()
            c._dock_charge_in_progress = False
    task = s._dock_charge_task = asyncio.create_task(camera())
    await asyncio.sleep(0)
    try:
        await s.tick()
        assert s._dock_charge_task is task and not task.done()
        assert not stopped.is_set()
        assert charger.calls == [] and (2, False) not in c.io.calls
    finally:
        await s._cancel_auto_dock_charge()


@pytest.mark.asyncio
@pytest.mark.parametrize('enabled', [False, True])
async def test_deferred_alarm_cannot_prevent_low_soc_cp_restart_or_create_navigation(monkeypatch, enabled):
    c, s, charger = setup(monkeypatch, enabled=enabled, manual=True, current=2)
    s.config = replace(s.config, charger_auto_restore_enabled=True)
    prime_charging(c, s, kind='manual_camera')
    s._charger_restore_armed = True
    c._charging = False
    c.io.cache.latest['DO'][0]['status'] = False
    for seq in range(1, 5):
        c._charging_status_seq = seq
        c._charging_status_at = time.monotonic()
        await s.tick()
    # An unverified old manual-camera flag is not proof of charging. With
    # Auto Charge ON, actual DO2 loss at CP/Low must permit direct CP START.
    assert charger.calls == (['start_charge'] if enabled else [])
    assert s._actual_do_state(2) is enabled
    assert s._dock_charge_task is None
    assert not c.navigation.calls


@pytest.mark.asyncio
@pytest.mark.parametrize('enabled', [False, True])
async def test_sql_departure_then_alarm_recovery_and_real_clear(monkeypatch, enabled):
    c, s, charger = setup(monkeypatch, enabled=enabled, manual=True, current=2)
    prime_charging(c, s)
    await s.tick()
    assert charger.calls == []
    await s.prepare_external_departure(reason='Daekhon SQL move')
    await s.tick()
    assert charger.calls == ['stop_charge', 'automatic_mode']
    assert s.external_departure_override and s._charger_departure_recovery_hold
    assert not s._dock_charge_verified and not s._auto_cycle_active
    await s.tick()
    assert len(charger.calls) == 2
    assert c._controller_alarms == ALARM
    c._controller_alarms = {'errors': []}
    c._controller_alarms_at = time.monotonic()
    c._charging = False
    await s.tick()
    assert not s._charger_departure_recovery_hold
    assert (5, False) in c.io.calls
    assert not c.navigation.calls
    await s.release_external_departure()
    assert not s._charger_cp_departure_requested


@pytest.mark.asyncio
@pytest.mark.parametrize('kind', ['station', 'pose', 'route'])
async def test_real_navigation_records_departure_before_rejected_command(monkeypatch, kind):
    c, s, charger = setup(monkeypatch, manual=True, current=2)
    prime_charging(c, s)
    async def reject(command, **kwargs):
        assert s._charger_cp_departure_requested
        assert s._charger_departure_target == 'LM8'
        raise RuntimeError('52204: new controller departure rejected')
    c.send_command = AsyncMock(side_effect=reject)
    nav = SeerNavigationService(c)
    with pytest.raises(RuntimeError, match='52204'):
        if kind == 'station':
            await nav.goto_station('LM8')
        elif kind == 'pose':
            await nav.goto_pose(4., 5., 0., station_id='LM8')
        else:
            await nav.goto_route(['CP1', 'LM8', 'CP1'])
    c._task_status = 5
    await s.tick()
    assert charger.calls == ['stop_charge', 'automatic_mode']
    assert c.send_command.await_count == 1  # Never replay another owner's request.


@pytest.mark.asyncio
async def test_active_external_move_recovers_but_a_cp_target_does_not(monkeypatch):
    c, s, charger = setup(monkeypatch, enabled=False, manual=True, current=2)
    prime_charging(c, s)
    c._target_id, c._task_status = 'CP1', 2
    await s.tick()
    assert charger.calls == []
    c._target_id = 'LM8'
    await s.tick()
    assert charger.calls == ['stop_charge', 'automatic_mode']


@pytest.mark.asyncio
async def test_request_for_cp_or_request_away_from_cp_does_not_arm_recovery(monkeypatch):
    c, s, charger = setup(monkeypatch, enabled=False, manual=True)
    c._controller_alarms, c._controller_alarms_at = ALARM, time.monotonic()
    s.note_navigation_departure('CP1')
    assert not s._charger_cp_departure_requested
    c._vda_node, c._x = 'LM9', 4.
    s.note_navigation_departure('LM8')
    await s.tick()
    assert not s._charger_cp_departure_requested
    assert charger.calls == []


@pytest.mark.asyncio
async def test_direct_departure_context_retires_after_real_departure(monkeypatch):
    c, s, charger = setup(monkeypatch, enabled=False, manual=True)
    c._controller_alarms, c._controller_alarms_at = ALARM, time.monotonic()
    s.note_navigation_departure('LM8')
    await s.tick()
    assert charger.calls == ['stop_charge', 'automatic_mode']
    c._vda_node, c._x, c._task_status = 'LM8', 4., 4
    await s.tick()
    assert not s._charger_cp_departure_requested
    assert not s._charger_departure_recovery_hold
    assert len(charger.calls) == 2
