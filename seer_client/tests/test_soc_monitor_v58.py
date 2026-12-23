import time
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest

from seer_client.charge_watch_log import (
    ACTIVE_CHARGE_TIMEOUT_S, check_active_charge, note_amr, note_do2, soc_status,
)
from seer_client.charge_reason import explain
from seer_client.protocol import ApiNumber, ApiPort
from seer_client.status import SeerStatusService
from test_cp_auto_charge_policy import setup


def battery_poll_status(vehicle, request):
    vehicle._physical_emergency = vehicle._driver_emergency = vehicle._soft_emergency = False
    vehicle._motor_flag = True
    vehicle._battery_known = False
    vehicle._ports = {ApiPort.STATE: SimpleNamespace(request=request)}
    vehicle.status_service = SeerStatusService(vehicle)
    vehicle.send_command = AsyncMock(return_value=dict(charging=False))
    return vehicle.status_service


@pytest.mark.asyncio
async def test_periodic_soc_reads_past_fresh_aggregate_and_triggers_low_charge(monkeypatch):
    vehicle, manager, charger = setup(monkeypatch, manual=True)
    manager.config = replace(manager.config, low_soc=85, high_soc=91)
    samples = iter([.86, .84, None])

    async def request(api, payload):
        assert api == ApiNumber.STATUS_ALL1
        return dict(battery_level=.86, task_status=0, target_id='', blocked=False, errors=[], fatals=[])

    status = battery_poll_status(vehicle, request)

    async def read_battery(timeout):
        response = dict(battery_level=next(samples), charging=False)
        status.apply(ApiNumber.STATUS_BATTERY, response)
        return response

    vehicle.get_battery_info = AsyncMock(side_effect=read_battery)
    await status.poll_once()
    await status.poll_once()
    assert vehicle.get_battery_info.await_count == 1
    await manager.tick()
    assert not charger.calls

    manager._soc_feedback_retry_at = 0.
    await status.poll_once()
    assert soc_status(vehicle, manager)['api'] == ApiNumber.STATUS_BATTERY
    assert vehicle._battery == 84.
    await manager.tick()
    assert charger.calls == ['start_charge'] and (2, True) in vehicle.io.calls

    manager._soc_feedback_retry_at = 0.
    await status.poll_once()
    soc = soc_status(vehicle, manager)
    assert soc['value'] == 84. and soc['fresh']
    assert 'SOC 값 없음' in soc['query_message']
    assert any(event['kind'] == 'SOC_READ' for event in manager._charge_summary_events)


@pytest.mark.asyncio
async def test_poll_keeps_aggregate_soc_when_auto_control_is_off(monkeypatch):
    vehicle, manager, charger = setup(monkeypatch, enabled=False)
    vehicle.get_battery_info = AsyncMock()
    payload = dict(battery_level=.23, task_status=0, target_id='', blocked=False, errors=[], fatals=[])
    status = battery_poll_status(vehicle, AsyncMock(return_value=payload))
    await status.poll_once()
    assert soc_status(vehicle, manager)['value'] == 23.
    vehicle.get_battery_info.assert_not_awaited()
    assert not charger.calls


def test_active_no_charge_timeout_records_causes_and_recovery(monkeypatch):
    vehicle, manager, _ = setup(monkeypatch)
    manager._auto_cycle_active = True
    manager._decision_reason = '충전기 START 미전송 · DO2 ON 미확인'
    note_do2(vehicle, {'DO':[{'id':2,'status':False}]}, api=1013)
    note_amr(vehicle, {'charging':False}, api=1007)
    manager._charge_charger_feedback = dict(observed_at=time.time(), monotonic=time.monotonic(),
        status={'output_current':0}, output_active=False, mode='MANUAL')
    check_active_charge(manager)
    assert manager._active_charge_feedback['state'] == 'WAITING'
    manager._active_charge_wait['since'] -= ACTIVE_CHARGE_TIMEOUT_S
    check_active_charge(manager)
    check_active_charge(manager)
    timeouts = [item for item in manager._charge_watch_events if item['kind'] == 'ACTIVE_CHARGE']
    assert len(timeouts) == 1
    timeout = timeouts[0]['detail']
    assert timeout['state'] == 'TIMEOUT' and timeout['elapsed_s'] >= ACTIVE_CHARGE_TIMEOUT_S
    for value in ('START 미전송', 'DO2 실출력 OFF', 'AMR 충전 신호 OFF', 'MANUAL · 출력 0 A'):
        assert value in timeout['message']

    note_do2(vehicle, {'DO':[{'id':2,'status':True}]}, api=1013)
    note_amr(vehicle, {'charging':True}, api=1007)
    manager._charge_charger_feedback.update(status={'output_current':3}, output_active=True)
    check_active_charge(manager)
    assert manager._active_charge_feedback['state'] == 'CONFIRMED'
    assert manager._charge_watch_events[-1]['kind'] == 'ACTIVE_CHARGE'


def test_active_timeout_ends_when_departure_takes_ownership(monkeypatch):
    _, manager, _ = setup(monkeypatch)
    manager._auto_cycle_active = True
    check_active_charge(manager)
    manager._active_charge_wait['since'] -= ACTIVE_CHARGE_TIMEOUT_S
    manager._external_departure_override = True
    check_active_charge(manager)
    assert manager._active_charge_wait is None and manager._active_charge_feedback == {}


@pytest.mark.parametrize('detail,reason', [
    (dict(stage='CONNECTING', error_type='TimeoutError'), 'TCP 연결 시간이 초과'),
    (dict(stage='REPLY_RECEIVED', response_stage='RESPONSE_DATA_TIMEOUT'), '응답 본문 수신 시간이 초과'),
    (dict(stage='REPLY_RECEIVED', response_stage='STATUS_INVALID'), '필수 상태값이 빠져'),
    (dict(stage='REPLY_RECEIVED', response_stage='API_REJECTED', ret_code=9), '응답 코드 9'),
])
def test_get_status_log_identifies_the_failing_stage(detail, reason):
    label, message = explain(dict(kind='CHARGER_COMM', detail=dict(action='getStatus', ip='192.0.2.41', port=19106, **detail)))
    assert label == '충전기 상태 조회 실패'
    assert reason in message and '192.0.2.41:19106' in message
