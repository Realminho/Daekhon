import asyncio
import io
import json
import time
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest

from seer_client.charge_watch_log import download, record
from seer_client.operator_charge_start import start
from test_cp_auto_charge_policy import setup
from test_high_soc_watch_v42 import charging
from test_post_charge_dz_ui_v14 import ui as web_ui
from test_post_charge_speed_ui_v13 import Handler


@pytest.mark.asyncio
async def test_low_equal_already_docked_retries_until_current_flows(monkeypatch):
    vehicle, service, pile = setup(monkeypatch, manual=True)
    vehicle._battery = service.config.low_soc
    vehicle._charging = True
    vehicle.status_service = SimpleNamespace(
        get_battery=AsyncMock(return_value={'charging': True, 'ret_code': 0}))
    await vehicle.io.set_do(2, True)
    real_send = pile.send

    def no_current_first_two(ip, action, **kwargs):
        result = real_send(ip, action, **kwargs)
        if action == 'start_charge' and pile.calls.count('start_charge') < 3:
            pile.current = 0
        return result

    monkeypatch.setattr('seer_client.charger_app_manual.send_charger_control', no_current_first_two)
    for _ in range(4):
        service._charge_keep_at = 0.
        service._charge_keep_retry_at = 0.
        await service.tick()
    assert pile.calls == ['start_charge'] * 3
    assert service._charge_keep_diagnostic['state'] == 'CHARGING'
    assert not vehicle.navigation.calls


@pytest.mark.asyncio
async def test_high_requires_live_amr_stop_even_when_charger_reports_zero(monkeypatch):
    vehicle, service, pile = charging(monkeypatch)
    live = AsyncMock(return_value={'ret_code': 0, 'charging': True})
    vehicle.status_service = SimpleNamespace(get_battery=live)
    await service.tick()
    assert pile.calls.count('stop_charge') >= 1
    assert service._high_soc_stop_status['state'] == 'WAIT_VERIFY'
    stop_count = pile.calls.count('stop_charge')
    service._high_soc_check_at = -float('inf')
    await service.tick()
    assert pile.calls.count('stop_charge') > stop_count
    live.return_value = {'ret_code': 0, 'charging': False}
    service._high_soc_check_at = -float('inf')
    await service.tick()
    assert service._high_soc_stop_status['state'] == 'VERIFIED'


@pytest.mark.asyncio
async def test_transient_dock_failure_retries_when_low_and_at_approach(monkeypatch):
    vehicle, service, _ = setup(monkeypatch)
    vehicle._vda_node = service.config.dock_charge_landmark
    vehicle._x, vehicle._y = 0., 0.
    vehicle._dock_charge_status = dict(error_code='CAMERA_DOCK_FAILED')
    failed = asyncio.get_running_loop().create_future()
    failed.set_exception(RuntimeError('camera docking failed: CAMERA_BUSY'))
    service._dock_charge_task = failed
    retry = AsyncMock()
    monkeypatch.setattr(service, '_auto_dock_charge_sequence', retry)
    await service.tick()
    assert not service._dock_charge_fault_latched
    assert service._dock_charge_retry_at > asyncio.get_running_loop().time()
    service._dock_charge_retry_at = 0.
    await service.tick()
    assert service._dock_charge_task is not None
    await service._dock_charge_task
    retry.assert_awaited_once()


@pytest.mark.asyncio
async def test_visual_alignment_then_charge_timeout_retries_at_cp_without_redocking(monkeypatch):
    vehicle, service, pile = setup(monkeypatch)
    vehicle._vda_node = service.config.dock_charge_landmark
    vehicle._dock_charge_status = dict(state='failed',camera_aligned=True,error_code='CHARGING_TIMEOUT')
    service._dock_charge_fault_latched = True
    await service.tick()
    assert service._cp_charge_started and pile.calls[-1]=='start_charge'
    assert service._dock_charge_task is None and not vehicle.navigation.calls


@pytest.mark.asyncio
@pytest.mark.parametrize('physical,driver,soft', [(True,False,False),(False,True,False),(False,False,True),(True,True,True)])
async def test_manual_start_can_charge_while_estop_inputs_stay_on(monkeypatch,physical,driver,soft):
    vehicle, service, pile = setup(monkeypatch, manual=True)
    monkeypatch.setattr(service, 'start', lambda: None)
    vehicle._emergency = True
    vehicle._physical_emergency, vehicle._driver_emergency, vehicle._soft_emergency = physical,driver,soft
    vehicle.get_emergency_state = AsyncMock(return_value=dict(
        ret_code=0, emergency=physical, driver_emc=driver, soft_emc=soft))
    await vehicle.io.set_do(2, False)
    vehicle.io.calls.clear()
    await start(vehicle)
    assert pile.calls == ['start_charge']
    assert vehicle._emergency and vehicle.get_emergency_state.await_count >= 2
    assert (2, True) in vehicle.io.calls and not vehicle.navigation.calls


@pytest.mark.asyncio
async def test_manual_start_requires_readback_if_controller_keeps_do2_off(monkeypatch):
    vehicle, service, pile = setup(monkeypatch, manual=True)
    vehicle._emergency = vehicle._physical_emergency = True
    vehicle._driver_emergency = vehicle._soft_emergency = False
    vehicle.get_emergency_state = AsyncMock(return_value=dict(
        ret_code=0, emergency=True, driver_emc=False, soft_emc=False))
    await vehicle.io.set_do(2, False)
    monkeypatch.setattr('seer_client.verified_charge_keep.EMC_DO2_CONFIRM_S',.02)
    vehicle.io.set_do=AsyncMock(return_value={'ret_code':0})
    with pytest.raises(RuntimeError, match='실제 DO2 OFF'):
        await start(vehicle)
    assert not pile.calls
    vehicle.io.set_do.assert_awaited_once_with(2,True)


def test_download_exports_old_and_current_complete_charge_records(monkeypatch,tmp_path):
    status_path=tmp_path/'status.json'
    monkeypatch.setenv('SEER_STATUS_CACHE_PATH',str(status_path))
    vehicle=SimpleNamespace(_battery=30.,auto_charge=SimpleNamespace())
    record(vehicle,'LOW_SOC',{'amr_charging':False})
    next(tmp_path.glob('charge-watch.????-??-??.jsonl')).rename(tmp_path/'charge-watch.previous.jsonl')
    record(vehicle,'HIGH_SOC_WATCH',{'do_state':False})
    with next(tmp_path.glob('charge-watch.????-??-??.jsonl')).open('ab') as output:output.write(b'{"partial":')
    events=[json.loads(line) for line in download(status_path).splitlines()]
    assert [event['kind'] for event in events] == ['LOW_SOC','HIGH_SOC_WATCH']


def test_auto_charge_page_downloads_the_selected_amr_log(web_ui,monkeypatch,tmp_path):
    from seer_client import webui
    _,web=web_ui
    monkeypatch.setitem(webui._SEER_MAP_VIEWS,'seer:R1',{'controller_status_path':tmp_path/'status.json'})
    (tmp_path/'charge-watch.jsonl').write_bytes(b'{"kind":"AUTO_DECISION"}\n')
    page=Handler('/auto-charge')
    web._dispatch_get(page)
    assert '/seer/auto-charge/log?key=seer%3AR1' in page.response[1]

    class DownloadHandler(Handler):
        def _query(self):return {'key':'seer:R1'}
        def send_response(self,status):self.status=status
        def send_header(self,name,value):self.headers_sent[name]=value
        def end_headers(self):pass

    handler=DownloadHandler('/seer/auto-charge/log?key=seer%3AR1')
    handler.wfile,handler.headers_sent=io.BytesIO(),{}
    web._dispatch_get(handler)
    assert handler.status==200
    assert handler.headers_sent['Content-Disposition']=='attachment; filename="auto-charge.jsonl"'
    assert json.loads(handler.wfile.getvalue())['kind']=='AUTO_DECISION'
