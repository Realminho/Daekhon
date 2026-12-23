import asyncio
import json
import time
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest

from seer_client import charger_app_manual as app
from seer_client.charge_watch_log import download, note_amr, note_do2, observe_waiting, trace
from seer_client.io import SeerIOService
from seer_client.status import CONTROLLER_STATUS_SCHEMA
from test_cp_auto_charge_policy import setup
from test_post_charge_dz_ui_v14 import ui as web_ui
from test_post_charge_speed_ui_v13 import Handler

_real_send=app.send_charger_control
_real_read=app.read_charger_app_status


class MockSocket:
    def __enter__(self):return self
    def __exit__(self,*args):pass
    def settimeout(self,timeout):pass
    def sendall(self,data):pass


def mock_charger(monkeypatch,*,current=0.,signal=False,manual=True):
    monkeypatch.setattr(app,'send_charger_control',_real_send)
    monkeypatch.setattr(app,'read_charger_app_status',_real_read)
    monkeypatch.setattr(app.socket,'create_connection',lambda *a,**kw:MockSocket())
    def reply(*args,operation,**kwargs):
        status=dict(is_manual=manual,output_current=current,output_voltage=51.8,
                    charging_mode='CHARGING' if current else 'NOT_CHARGING',charging_signal=signal)
        return dict(response_json=dict(status=status,init_status=dict(start_charging=True),ret_code=0),
                    response_hex='',acknowledged=True,recognized=True,read_success=operation=='status',
                    received_bytes=110,stage='valid_reply',detail='API 응답',ret_code=0)
    monkeypatch.setattr(app,'_read_robokit16_response',reply)


@pytest.mark.asyncio
async def test_start_ack_retains_actual_zero_current_and_do2_feedback(monkeypatch,tmp_path):
    vehicle,service,_=setup(monkeypatch)
    monkeypatch.setenv('SEER_STATUS_CACHE_PATH',str(tmp_path/'controller.json'))
    mock_charger(monkeypatch,current=0.,signal=False)
    note_do2(vehicle,{'DO':[{'id':2,'valid':True,'status':True}]},api=1013)
    note_amr(vehicle,dict(charging=True,current=-3.0,voltage=51.5),api=1007)

    @trace('AUTO_CHARGE')
    async def attempt(vehicle):
        await asyncio.to_thread(app.send_charger_control,charger_ip='192.0.2.41',action='start_charge')
        await asyncio.to_thread(app.read_charger_app_status,'192.0.2.41')

    await attempt(vehicle)
    events=[json.loads(line) for line in download(tmp_path/'controller.json').splitlines()]
    start,status=(event for event in events if event['kind']=='CHARGER_COMM')
    assert start['detail']['acknowledged'] and start['detail']['request_flags']['start_charging']
    assert start['detail']['requested_mode']=='MANUAL' and start['detail']['start_requested'] is True
    assert start['context']['do2']['state'] is True and start['source']=='AUTO_CHARGE'
    assert status['detail']['init_status']['start_charging'] is True
    assert status['context']['charger']['status']['output_current']==0
    assert status['context']['charger']['status']['charging_signal'] is False
    assert status['context']['amr_charge']['charging'] is True
    assert status['context']['amr_charge']['current_a']==-3.0
    assert status['detail']['observed_mode']=='MANUAL'


@pytest.mark.asyncio
async def test_auto_mode_request_is_distinct_from_output_start_in_auto(monkeypatch):
    vehicle,service,_=setup(monkeypatch)
    mock_charger(monkeypatch,current=0.,manual=False)

    @trace('AUTO_CHARGE')
    async def operation(vehicle):
        await asyncio.to_thread(app.send_charger_control,'192.0.2.41','automatic_mode')
        await asyncio.to_thread(app.read_charger_app_status,'192.0.2.41')
        mock_charger(monkeypatch,current=3.,signal=True,manual=False)
        await asyncio.to_thread(app.read_charger_app_status,'192.0.2.41')

    await operation(vehicle)
    mode,off,on=[event['detail'] for event in service._charge_watch_events if event['kind']=='CHARGER_COMM']
    assert mode['requested_mode']=='AUTO' and mode['start_requested'] is False
    assert off['observed_mode']=='AUTO' and off['output_active'] is False
    assert on['observed_mode']=='AUTO' and on['output_transition']=='OUTPUT_STARTED'


@pytest.mark.asyncio
async def test_logs_stop_sent_without_reply_and_rejects_stale_status(monkeypatch):
    vehicle,service,_=setup(monkeypatch)
    mock_charger(monkeypatch,current=2.,signal=True)
    @trace('HIGH_SOC')
    async def operation(vehicle):
        await asyncio.to_thread(app.read_charger_app_status,'192.0.2.41')
        def timed_out(*args,**kwargs):raise TimeoutError('response timeout')
        monkeypatch.setattr(app,'_read_robokit16_response',timed_out)
        with pytest.raises(TimeoutError):
            await asyncio.to_thread(app.send_charger_control,'192.0.2.41','stop_charge')
        with pytest.raises(TimeoutError):
            await asyncio.to_thread(app.read_charger_app_status,'192.0.2.41')
    await operation(vehicle)
    stop,read=service._charge_watch_events[-2:]
    assert stop['detail']['stage']=='REQUEST_SENT' and stop['detail']['request_flags']['stop_charging']
    assert stop['detail']['error_type']=='TimeoutError' and stop['source']=='HIGH_SOC'
    assert read['context']['charger']['status']['output_current']==2.
    assert not read['context']['charger']['fresh'] and not read['context']['charger_last_read']['ok']


@pytest.mark.asyncio
async def test_low_block_logs_reason_and_observes_only_reads(monkeypatch):
    vehicle,service,pile=setup(monkeypatch)
    mock_charger(monkeypatch)
    vehicle._emergency=True
    vehicle.send_command=AsyncMock(return_value={'DO':[{'id':2,'status':False}]})
    vehicle.io=SeerIOService(vehicle)
    await service.tick()
    await observe_waiting(service)
    events=service._charge_watch_events
    policy=next(event for event in events if event['kind']=='AUTO_POLICY')
    assert policy['context']['soc']['band']=='LOW'
    assert '비상정지 입력' in policy['detail']['message']
    reads=[event for event in events if event['kind']=='CHARGER_COMM']
    assert len(reads)==1 and reads[0]['detail']['action']=='getStatus'
    assert reads[0]['context']['do2']['state'] is False
    assert reads[0]['context']['charger']['status']['output_current']==0.
    assert all(call.args[0]=='query_io' for call in vehicle.send_command.await_args_list)
    assert not vehicle.navigation.calls and not pile.calls


@pytest.mark.asyncio
async def test_do2_requested_on_does_not_change_readback(monkeypatch):
    vehicle,service,_=setup(monkeypatch)
    vehicle.send_command=AsyncMock(side_effect=[{'DO':[{'id':2,'status':False}]},{'ret_code':0}])
    vehicle.io=SeerIOService(vehicle)
    await vehicle.io.query()
    await vehicle.io.set_do(2,True)
    event=service._charge_watch_events[-1]
    assert event['kind']=='DO2_WRITE' and event['detail']['requested'] is True
    assert event['context']['do2']['state'] is False


def test_autocharge_screen_exposes_recent_timeline(web_ui,monkeypatch,tmp_path):
    from seer_client import webui
    _,web=web_ui
    path=tmp_path/'controller.json'
    event=dict(at=time.time(),kind='AUTO_POLICY',detail=dict(message='Low SOC 대기'))
    path.write_text(json.dumps(dict(schema=CONTROLLER_STATUS_SCHEMA,updated_at=time.time(),
                        auto_charge_watch_events=[event])),encoding='utf-8')
    monkeypatch.setitem(webui._SEER_MAP_VIEWS,'seer:R1',{'controller_status_path':path})
    page=Handler('/auto-charge')
    web._dispatch_get(page)
    assert '최근 충전 판단·통신·실상태' in page.response[1]
    live=Handler('/seer/auto-charge/status')
    web._dispatch_get(live)
    from seer_client.charge_log_view import time_kst
    assert live.response[1]['robots']['seer:R1']['charge_watch_events']==[dict(event,at_kst=time_kst(event['at']))]
