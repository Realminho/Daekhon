import csv
import io
import json
import time

import pytest

from seer_client.charge_log_view import csv_export, recent_reasons
from seer_client.charge_reason import explain
from seer_client.charge_watch_log import record
from seer_client.status import CONTROLLER_STATUS_SCHEMA
from test_high_soc_watch_v42 import charging
from test_post_charge_dz_ui_v14 import ui as web_ui
from test_post_charge_speed_ui_v13 import Handler


def test_low_start_ack_do2_and_charger_signal_with_zero_current_are_distinct():
    event = dict(kind='LIVE_CHARGE', source='AUTO_CHARGE',
        detail=dict(state='START_REQUESTED', do2=True, amr_charging=False),
        context=dict(auto_enabled=True, soc=dict(band='LOW'),
            charger=dict(fresh=True,status=dict(output_current=0,charging_signal=True))))
    label, reason = explain(event)
    assert label == '충전 시작 미확인'
    assert 'Low SOC' in reason and 'DO2 ON' in reason and 'START 수락' in reason
    assert '출력이 0 A' in reason and 'AMR 충전 신호는 OFF' in reason
    assert '충전기도 충전 신호를 ON' in reason
    event['context']['charger']['fresh'] = False
    assert explain(event)[0] == '충전 시작 요청 수락'
    assert '0 A' not in explain(event)[1]


def test_low_wait_uses_actual_policy_block_and_manual_start_is_not_labeled_as_auto():
    event = dict(kind='AUTO_POLICY', detail=dict(message='안전 상태 또는 정지 상태 확인 중'),
                 context=dict(auto_enabled=True,soc=dict(band='LOW')))
    assert explain(event)[1] == '배터리가 Low SOC 이하입니다. 안전 상태 또는 정지 상태 확인 중'
    event.update(kind='CHARGER_COMM',source='WEBUI_CHARGE_START',
                 detail=dict(action='start_charge',acknowledged=True))
    assert 'Low SOC' not in explain(event)[1]


def test_high_pending_and_verified_have_different_reasons():
    event = dict(kind='HIGH_SOC_WATCH',
        detail=dict(state='WAIT_VERIFY',do_state=True,amr_charging=True),
        context=dict(charger=dict(fresh=True,status=dict(output_current=2.1))))
    status, reason = explain(event)
    assert status == '충전 중단 재시도'
    assert 'DO2가 여전히 ON' in reason and '2.1 A' in reason and '아직 켜져' in reason
    event['detail'] = dict(state='VERIFIED',do_state=False,amr_charging=False)
    assert explain(event) == ('충전 중단 확인','High SOC 조건으로 충전이 꺼진 것을 확인했습니다. DO2는 OFF입니다.')


@pytest.mark.asyncio
@pytest.mark.parametrize('current,manually_changed',[(3.5,False),(0.,True)])
async def test_high_recheck_captures_evidence_before_stop(monkeypatch,current,manually_changed):
    vehicle, service, pile = charging(monkeypatch)
    await service.tick()
    pile.current = current
    pile.manual = manually_changed
    service._high_soc_check_at = -float('inf')
    await service.tick()
    event = next(event for event in service._charge_summary_events if event['kind']=='HIGH_SOC_RECHECK')
    assert event['detail']['charger_readback']['output_current'] == current
    status, reason = explain(event)
    if manually_changed:
        assert status == '충전기 모드 재확인' and '수동 모드로' in reason
    else:
        assert status == 'High SOC 이후 전류 재출력'
        assert '3.5 A' in reason and '주체는 미확인' in reason
    assert pile.current == 0.


def routine_poll(at):
    return dict(kind='CHARGER_COMM',at=at,detail=dict(action='getStatus',read_success=True))


def test_routine_charger_polls_cannot_evict_summary_or_fill_csv(monkeypatch):
    vehicle, service, _ = charging(monkeypatch)
    record(vehicle,'HIGH_SOC_WATCH',dict(state='VERIFIED',do_state=False,amr_charging=False))
    for _ in range(65):
        record(vehicle,'CHARGER_COMM',dict(action='getStatus',read_success=True))
    assert all(event['kind']=='CHARGER_COMM' for event in service._charge_watch_events)
    assert recent_reasons(service._charge_summary_events)[0]['display_label']=='충전 중단 확인'
    history = [*service._charge_summary_events, *[routine_poll(time.time()) for _ in range(10)]]
    raw = '\n'.join(json.dumps(event) for event in history).encode('utf-8')
    rows = list(csv.DictReader(io.StringIO(csv_export(raw).decode('utf-8-sig'))))
    assert len(rows)==1 and rows[0]['충전 결과']=='충전 중단 확인'
    assert 'High SOC' in rows[0]['이해하기 쉬운 사유']


def test_webui_prefers_operator_summary_over_healthy_query_rows(web_ui,monkeypatch,tmp_path):
    from seer_client import webui
    _, web = web_ui
    path = tmp_path/'status.json'
    path.write_text(json.dumps(dict(schema=CONTROLLER_STATUS_SCHEMA,updated_at=time.time(),
        auto_charge_watch_events=[routine_poll(time.time())],
        auto_charge_summary_events=[dict(kind='OFF_REQUEST',at=time.time(),detail=dict(reason='HIGH_SOC'))])),
        encoding='utf-8')
    monkeypatch.setitem(webui._SEER_MAP_VIEWS,'seer:R1',{'controller_status_path':path})
    page = Handler('/auto-charge')
    web._dispatch_get(page)
    assert '충전 사유' in page.response[1] and '판단·통신 상세' in page.response[1]
    live = Handler('/seer/auto-charge/status')
    web._dispatch_get(live)
    robot = live.response[1]['robots']['seer:R1']
    assert robot['charge_summary_events'][0]['display_label']=='High SOC 충전 중단 요청'
    assert robot['charge_watch_events'][0]['kind']=='CHARGER_COMM'
