import time
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest

from seer_client import charger_app_manual, low_soc_cp_retry
from seer_client.charge_watch_log import check_active_charge, note_amr, note_do2
from seer_client.dock_charge_policy import motor_decision
from test_cp_auto_charge_policy import setup


async def pending_charge(monkeypatch, *, soc=50., do2=True):
    vehicle, manager, charger = setup(monkeypatch, manual=True)
    vehicle._station = 'LM1'
    manager.config = replace(manager.config, charge_cp='LM1', low_soc=50.)
    vehicle._battery = soc
    vehicle._charging = False
    vehicle.status_service = SimpleNamespace(get_battery=AsyncMock(return_value={'charging': False}))
    vehicle._dock_flight_status = dict(kind='CP_CHARGE', state='WAIT_CHARGING', session='old')
    manager._auto_cycle_active = manager._cp_charge_started = True
    await vehicle.io.set_do(2, do2)
    await vehicle.io.set_do(5, False)
    manager._dock_signal_state = False
    vehicle.io.calls.clear()
    manager._charge_keep_at = time.monotonic() + 120.
    return vehicle, manager, charger


def age_wait(manager, seconds):
    scope, _ = manager._low_soc_cp_no_charge_since
    manager._low_soc_cp_no_charge_since = (scope, time.monotonic() - seconds)


@pytest.mark.asyncio
@pytest.mark.parametrize('soc,do2', [(50., False), (49., True)])
async def test_low_soc_idle_restarts_in_place_and_can_confirm_actual_charge(monkeypatch, soc, do2):
    vehicle, manager, charger = await pending_charge(monkeypatch, soc=soc, do2=do2)
    await manager.tick()
    age_wait(manager, 14.)
    await manager.tick()
    assert manager.auto_cycle_active and not charger.calls
    age_wait(manager, 16.)
    await manager.tick()
    assert not manager.auto_cycle_active and not manager._cp_charge_started
    assert vehicle._dock_flight_status['state'] == 'IDLE'
    assert not vehicle.io.calls and not charger.calls
    await manager.tick()
    assert manager.auto_cycle_active and charger.calls == ['start_charge']
    assert vehicle.io.calls == ([] if do2 else [(2, True)])
    assert not vehicle.navigation.calls
    assert vehicle._dock_flight_status['state'] == 'CHARGE_CONFIRMING'
    assert manager._charge_keep_diagnostic['state'] == 'START_REQUESTED'
    note_do2(vehicle, {'DO': [{'id': 2, 'status': True}]}, api=1013)
    note_amr(vehicle, {'charging': True}, api=1007)
    manager._charge_charger_feedback = dict(observed_at=time.time(), monotonic=time.monotonic(),
        output_active=True, status={'output_current': 2.})
    check_active_charge(manager)
    assert vehicle._dock_flight_status['state'] == 'CHARGING_CONFIRMED'
    assert manager._low_soc_cp_retry_scope is None


@pytest.mark.asyncio
async def test_above_low_continues_original_recovery_without_idle(monkeypatch):
    vehicle, manager, charger = await pending_charge(monkeypatch, soc=51.)
    manager._charge_keep_at = 0.
    manager._charge_keep_loss_since = time.monotonic() - 16.
    await manager.tick()
    assert manager.auto_cycle_active and charger.calls == ['start_charge']
    assert getattr(manager, '_low_soc_cp_retry_pending', None) is None
    assert not vehicle.navigation.calls


@pytest.mark.asyncio
async def test_idle_reset_preserves_charger_reconnect_interval_and_fallback_limit(monkeypatch):
    vehicle, manager, charger = await pending_charge(monkeypatch)
    await manager.tick()
    age_wait(manager, 16.)
    manager._charge_keep_charger_read_at = time.monotonic() + 30.
    manager._charge_keep_fallback_starts = 3
    retry_at = manager._charge_keep_charger_read_at
    reads = []
    original = charger_app_manual.read_charger_app_status

    def read(*args, **kwargs):
        reads.append(True)
        return original(*args, **kwargs)

    monkeypatch.setattr(charger_app_manual, 'read_charger_app_status', read)
    await manager.tick()
    assert not manager.auto_cycle_active
    await manager.tick()
    assert manager.auto_cycle_active and not reads and not charger.calls
    assert manager._charge_keep_charger_read_at == retry_at and manager._charge_keep_fallback_starts == 3
    assert not await low_soc_cp_retry.tick(manager, at_cp=True)
    assert not vehicle.navigation.calls
    manager._charge_keep_at = manager._charge_keep_charger_read_at = 0.
    await manager.tick()
    assert reads and charger.calls == ['start_charge']


@pytest.mark.asyncio
@pytest.mark.parametrize('owner', ['sql_departure', 'motor_recovery', 'camera_docking', 'operator_stop', 'high_soc'])
async def test_idle_retry_yields_to_existing_command_and_safety_priorities(monkeypatch, owner):
    vehicle, manager, charger = await pending_charge(monkeypatch)
    await manager.tick()
    age_wait(manager, 16.)
    await manager.tick()
    assert not manager.auto_cycle_active
    if owner == 'sql_departure':
        manager._external_departure_override = True
    elif owner == 'motor_recovery':
        vehicle.motor_recovery = SimpleNamespace(active=True)
    elif owner == 'camera_docking':
        vehicle._dock_soc_policy = dict(active=True, session='new-dock')
        vehicle._dock_flight_status = dict(kind='CAMERA', state='RUNNING', session='new-dock')
    elif owner == 'operator_stop':
        manager._operator_charge_stop = True
    else:
        vehicle._battery = manager.config.high_soc
    await manager.tick()
    assert 'start_charge' not in charger.calls and (2, True) not in vehicle.io.calls
    assert not vehicle.navigation.calls


@pytest.mark.asyncio
async def test_idle_rearm_after_camera_completion_preserves_dock_latch_and_do5(monkeypatch):
    vehicle, manager, charger = await pending_charge(monkeypatch)
    vehicle._dock_flight_status = dict(kind='CAMERA', state='SUCCESS', session='completed-dock')
    manager._dock_charge_verified = manager._dock_latched = True
    await vehicle.io.set_do(5, True)
    vehicle.io.calls.clear()
    await manager.tick()
    age_wait(manager, 16.)
    await manager.tick()
    assert not manager.auto_cycle_active
    assert manager._dock_charge_verified and manager._dock_latched
    assert vehicle._dock_flight_status['state'] == 'SUCCESS'
    await manager.tick()
    assert charger.calls == ['start_charge']
    assert (5, False) not in vehicle.io.calls and not vehicle.navigation.calls


@pytest.mark.asyncio
async def test_other_position_does_not_get_in_place_cycle_reset(monkeypatch):
    vehicle, manager, _ = await pending_charge(monkeypatch)
    await manager.tick()
    age_wait(manager, 16.)
    vehicle._vda_node = 'LM6'
    assert not await low_soc_cp_retry.tick(manager, at_cp=False)
    assert manager.auto_cycle_active and not vehicle.io.calls


@pytest.mark.parametrize('cached,direct', [(91., 45.), (45., 91.)])
def test_high_soc_wins_when_motor_and_adapter_samples_share_clock_tick(monkeypatch, cached, direct):
    vehicle, manager, _ = setup(monkeypatch)
    manager.config = replace(manager.config, high_soc=91.)
    stamp = time.monotonic()
    vehicle._battery = cached
    vehicle._battery_last_accepted_at = stamp
    vehicle._motor_restore_soc_sample = dict(valid=True, sampled_at=stamp, soc=direct)
    manager._cp_charge_started = True
    assert motor_decision(vehicle) == 'STOP_HIGH'
