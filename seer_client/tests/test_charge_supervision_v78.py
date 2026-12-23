import json
import time
from types import SimpleNamespace

import pytest

from seer_client import charge_log_health, charger_app_manual, verified_charge_keep
from seer_client.charge_watch_log import (
    check_active_charge, note_do2, record, supervise_log_and_soc)
from test_charge_no_output_v77 import docked_charge
from test_cp_auto_charge_policy import setup
from test_adapter_recovery_v57 import managed


def test_soc_warnings_fire_once_per_threshold_and_require_fresh_feedback(monkeypatch, tmp_path):
    vehicle, manager, _ = setup(monkeypatch)
    monkeypatch.setenv('SEER_STATUS_CACHE_PATH', str(tmp_path / 'controller.json'))
    for value in (35, 30, 29, 20, 19, 10, 9):
        vehicle._battery = value
        supervise_log_and_soc(manager)
    warnings = [event for event in manager._charge_watch_events if event['kind'] == 'BATTERY_SOC_ALERT']
    assert [event['detail']['threshold'] for event in warnings] == [30, 20, 10]
    vehicle._battery = 40
    vehicle._battery_last_accepted_at = time.monotonic() - 40.
    supervise_log_and_soc(manager)
    assert manager._charge_soc_warning['threshold'] == 10
    vehicle._battery_last_accepted_at = time.monotonic()
    supervise_log_and_soc(manager)
    assert manager._charge_soc_warning['threshold'] is None


def test_log_gap_reconstructs_last_timestamp_after_adapter_restart(monkeypatch, tmp_path):
    status = tmp_path / 'controller.json'
    monkeypatch.setenv('SEER_STATUS_CACHE_PATH', str(status))
    before = time.time() - 146 * 60
    day = charge_log_health.time_kst(before)[:10]
    path = tmp_path / f'charge-watch.{day}.jsonl'
    path.write_text(json.dumps({'kind': 'CHARGER_COMM', 'at': before, 'soc': 9}) + '\n',
                    encoding='utf-8')
    assert charge_log_health.live_status(status)['state'] == 'GAP'
    vehicle, manager, _ = setup(monkeypatch)
    record(vehicle, 'CHARGE_LOG_HEARTBEAT', {})
    assert charge_log_health.live_status(status)['state'] == 'OK'
    gap = manager._charge_watch_last_gap
    assert gap['last_record_at'] == before and gap['elapsed_s'] >= 146 * 60
    record(vehicle, 'CHARGE_LOG_HEARTBEAT', {})
    events = [event for event in manager._charge_watch_events if event['kind'] == 'CHARGE_LOG_RESUMED']
    assert len(events) == 1


def test_missing_logs_are_distinguished_from_a_gap(tmp_path):
    assert charge_log_health.live_status(tmp_path / 'controller.json')['state'] == 'WAIT_FIRST_LOG'


def test_do2_falling_edge_records_on_duration_and_local_write(monkeypatch):
    vehicle, manager, _ = setup(monkeypatch)
    manager._auto_cycle_active = True
    record(vehicle, 'DO2_WRITE', dict(requested=True, outcome='REPLY', ret_code=0))
    note_do2(vehicle, {'DO': [{'id': 2, 'status': True}]}, api=1013)
    manager._charge_do_on_since -= 120.
    note_do2(vehicle, {'DO': [{'id': 2, 'status': False}]}, api=1100)
    event = next(event for event in manager._charge_watch_events if event['kind'] == 'CHARGE_DO2_DROPPED')
    assert event['detail']['on_duration_s'] >= 120.
    assert event['detail']['last_local_write']['requested'] is True


@pytest.mark.asyncio
async def test_status_query_failure_can_try_independent_start_with_recent_manual(monkeypatch):
    vehicle, manager, charger = await docked_charge(monkeypatch)
    manager._charge_keep_mode_readback = (manager.config.charger_ip, time.monotonic(), True)
    def timeout(*args, **kwargs):
        raise TimeoutError('getStatus response timeout')
    monkeypatch.setattr(charger_app_manual, 'read_charger_app_status', timeout)
    await verified_charge_keep.tick(manager)
    assert charger.calls == ['start_charge']
    assert manager._charge_keep_diagnostic['state'] == 'WAIT_CHARGER_STATUS'
    assert manager._charge_keep_diagnostic['start_acknowledged'] is True
    assert not vehicle.io.calls


@pytest.mark.asyncio
async def test_reconnect_keeps_retrying_at_30s_and_restores_observed_do2(monkeypatch):
    vehicle, manager, charger = await docked_charge(monkeypatch)
    def timeout(*args, **kwargs):
        raise TimeoutError('TCP connect timeout')
    monkeypatch.setattr(charger_app_manual, 'read_charger_app_status', timeout)
    for expected in (5, 10, 20, 30, 30, 30):
        manager._charge_keep_at = manager._charge_keep_charger_read_at = 0.
        await verified_charge_keep.tick(manager)
        assert manager._charge_keep_diagnostic['retry_in_s'] == expected
    assert manager._charge_keep_charger_failures == 6
    await vehicle.io.set_do(2, False)
    vehicle.io.calls.clear()
    manager._charge_keep_at = 0.
    await verified_charge_keep.tick(manager)
    assert vehicle.io.calls == [(2, True)]
    assert manager._charge_keep_charger_failures == 6 and not charger.calls


@pytest.mark.asyncio
async def test_initial_cp_status_outage_keeps_do2_and_hands_off_to_reconnect(monkeypatch):
    vehicle, manager, charger = setup(monkeypatch, manual=True)
    vehicle._battery = 25
    vehicle._charging = False
    def timeout(*args, **kwargs):
        raise TimeoutError('TCP connect timeout')
    monkeypatch.setattr(charger_app_manual, 'read_charger_app_status', timeout)
    await manager.tick()
    assert manager._cp_charge_started and manager._auto_cycle_active
    assert (2, True) in vehicle.io.calls and (2, False) not in vehicle.io.calls
    assert not charger.calls
    await manager.tick()
    assert manager._charge_keep_diagnostic['state'] == 'WAIT_CHARGER_STATUS'


def test_active_wait_expires_into_charger_reconnecting(monkeypatch):
    vehicle, manager, _ = setup(monkeypatch)
    vehicle._battery = 25
    manager._auto_cycle_active = True
    vehicle._dock_flight_status = dict(kind='CP_CHARGE', state='WAIT_CHARGING')
    manager._charge_charger_last_read = dict(observed_at=time.time(), monotonic=time.monotonic(),
        ok=False, error='TCP timeout')
    check_active_charge(manager)
    manager._active_charge_wait['since'] -= 16.
    check_active_charge(manager)
    report = manager._active_charge_feedback
    assert report['state'] == 'CHARGER_RECONNECTING' and 'TCP timeout' in report['message']
    assert vehicle._dock_flight_status['state'] == 'CHARGER_RECONNECTING'


def test_adapter_process_exit_restarts_on_next_monitor_tick(managed, tmp_path):
    controller, clock, events = managed
    assert controller.start()[0]
    controller._process.returncode = 17
    clock.now += 2.
    controller.recover_offline(SimpleNamespace(connection_state='ONLINE', state_ts=1011.), busy=True)
    assert [event[0] for event in events] == ['start', 'start']
    assert controller.recovery_status['state'] == 'WAIT_ONLINE'
    rows = [json.loads(line) for line in (tmp_path / 'adapter-recovery.jsonl').read_text(encoding='utf-8').splitlines()]
    assert rows[0]['state'] == 'PROCESS_EXITED' and '17' in rows[0]['message']
