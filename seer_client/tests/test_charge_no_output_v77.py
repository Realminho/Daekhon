import time
from unittest.mock import AsyncMock

import pytest

from seer_client import charger_app_manual, verified_charge_keep
from seer_client.charge_reason import explain
from test_cp_auto_charge_policy import setup


async def docked_charge(monkeypatch):
    vehicle, manager, charger = setup(monkeypatch, manual=True)
    vehicle._battery = 25
    vehicle._charging = False
    vehicle.status_service = AsyncMock()
    vehicle.status_service.get_battery.return_value = {'charging': False}
    manager._cp_charge_started = True
    await vehicle.io.set_do(2, True)
    vehicle.io.calls.clear()
    return vehicle, manager, charger


def age_no_output(manager):
    now = time.monotonic()
    manager._charge_keep_at = 0.
    manager._charge_keep_no_output_since = now - 16.
    manager._charge_keep_no_output_seen_at = now - 2.


def latch_start(charger, monkeypatch, *, stop_works=True):
    started = True
    reads_after_stop = 0
    original_read = charger.read
    original_send = charger.send

    def read(*args, **kwargs):
        nonlocal reads_after_stop
        result = original_read(*args, **kwargs)
        if started:
            result['status'].update(equipment_status='RUNNING',
                charging_mode='MANUAL_ELECTRODE_CHARGING', output_current=.2)
            result['response_json']['init_status'] = {'start_charging': True}
        elif charger.calls and charger.calls[-1] == 'stop_charge':
            reads_after_stop += 1
        return result

    def send(ip, action, **kwargs):
        nonlocal started
        if action == 'stop_charge' and stop_works:
            started = False
        if action == 'start_charge':
            assert reads_after_stop == 2
        return original_send(ip, action, **kwargs)

    monkeypatch.setattr(charger_app_manual, 'read_charger_app_status', read)
    monkeypatch.setattr(charger_app_manual, 'send_charger_control', send)


@pytest.mark.asyncio
async def test_currentless_running_charger_rearms_without_do_or_navigation(monkeypatch):
    vehicle, manager, charger = await docked_charge(monkeypatch)
    latch_start(charger, monkeypatch)
    age_no_output(manager)
    await verified_charge_keep.tick(manager)
    assert charger.calls == ['stop_charge', 'start_charge']
    assert not vehicle.navigation.calls and not vehicle.io.calls
    assert manager._charge_keep_diagnostic['recovery'] == 'MANUAL_NO_OUTPUT'
    assert manager._charge_keep_diagnostic['state'] == 'START_REQUESTED'
    assert explain({'kind': 'LIVE_CHARGE', 'detail': manager._charge_keep_diagnostic})[0] == '충전기 무출력 복구'
    vehicle.status_service.get_battery.return_value = {'charging': True}
    manager._charge_keep_at = 0.
    await verified_charge_keep.tick(manager)
    assert manager._charge_keep_diagnostic['state'] == 'CHARGING'
    assert charger.calls == ['stop_charge', 'start_charge']


@pytest.mark.asyncio
async def test_stop_ack_without_physical_stop_never_sends_start_in_reset(monkeypatch):
    vehicle, manager, charger = await docked_charge(monkeypatch)
    latch_start(charger, monkeypatch, stop_works=False)
    age_no_output(manager)
    await verified_charge_keep.tick(manager)
    assert charger.calls == ['stop_charge']
    assert manager._charge_keep_diagnostic['state'] == 'PAUSED'
    assert not vehicle.io.calls


@pytest.mark.asyncio
async def test_high_soc_after_recovery_stop_prevents_start(monkeypatch):
    vehicle, manager, charger = await docked_charge(monkeypatch)
    latch_start(charger, monkeypatch)
    send = charger_app_manual.send_charger_control

    def stop_at_high(ip, action, **kwargs):
        result = send(ip, action, **kwargs)
        if action == 'stop_charge':
            vehicle._battery = manager.config.high_soc
        return result

    monkeypatch.setattr(charger_app_manual, 'send_charger_control', stop_at_high)
    age_no_output(manager)
    await verified_charge_keep.tick(manager)
    assert charger.calls == ['stop_charge']
    assert not vehicle.io.calls


@pytest.mark.asyncio
@pytest.mark.parametrize('block', ['stale_soc', 'high_soc', 'departure', 'operator_stop', 'dock', 'amr_unknown'])
async def test_no_reset_when_feedback_or_work_ownership_blocks_it(monkeypatch, block):
    vehicle, manager, charger = await docked_charge(monkeypatch)
    latch_start(charger, monkeypatch)
    age_no_output(manager)
    if block == 'stale_soc':
        vehicle._battery_last_accepted_at = time.monotonic() - 30.
    elif block == 'high_soc':
        vehicle._battery = manager.config.high_soc
    elif block == 'departure':
        manager._charger_cp_departure_requested = True
    elif block == 'operator_stop':
        manager._operator_charge_stop = True
    elif block == 'dock':
        vehicle._dock_charge_in_progress = True
    else:
        vehicle.status_service.get_battery.return_value = {}
    await verified_charge_keep.tick(manager)
    assert not charger.calls and not vehicle.io.calls


@pytest.mark.asyncio
async def test_getstatus_timeout_backoff_blocks_writes_and_recovers(monkeypatch):
    _, manager, charger = await docked_charge(monkeypatch)
    reads = []

    def timeout(*args, **kwargs):
        reads.append(1)
        raise TimeoutError('connection timed out')

    monkeypatch.setattr(charger_app_manual, 'read_charger_app_status', timeout)
    await verified_charge_keep.tick(manager)
    assert manager._charge_keep_diagnostic['state'] == 'WAIT_CHARGER_STATUS'
    assert manager._charge_keep_diagnostic['retry_in_s'] == 5.
    manager._charge_keep_at = 0.
    await verified_charge_keep.tick(manager)
    assert len(reads) == 1 and not charger.calls
    manager._charge_keep_at = manager._charge_keep_charger_read_at = 0.
    await verified_charge_keep.tick(manager)
    assert manager._charge_keep_diagnostic['retry_in_s'] == 10.
    monkeypatch.setattr(charger_app_manual, 'read_charger_app_status', charger.read)
    manager._charge_keep_at = manager._charge_keep_charger_read_at = 0.
    await verified_charge_keep.tick(manager)
    assert charger.calls == ['start_charge']
    assert manager._charge_keep_charger_retry_delay == 0.
