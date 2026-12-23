"""Opt-in settings, operator Action, enable readback and mode-6 wire speed."""
import asyncio
import copy
import json
import time
from pathlib import Path
from types import SimpleNamespace
import pytest

from seer_client.motor_recovery import load_settings, save_settings
from test_motor_recovery_v20 import make_client, alarm, motor_writes
from test_post_charge_dz_ui_v14 import ui
from test_post_charge_speed_ui_v13 import Handler




def test_auto_recovery_defaults_off_and_has_no_device_side_effect(monkeypatch):
    from seer_client.client import SeerClient
    monkeypatch.delenv('SEER_MOTOR_52135_RECOVERY',raising=False)
    monkeypatch.delenv('SEER_STATUS_CACHE_PATH',raising=False)
    c=SeerClient('192.0.2.40')
    assert not c.motor_recovery.enabled
    assert c.motor_recovery._names()==('Motor','Motor1')
    assert not c.motor_recovery.active


def test_settings_are_persistent_per_amr_and_strict(tmp_path):
    assert load_settings(tmp_path,robot_ip='r1')['enabled'] is False
    save_settings(tmp_path,robot_ip='r1',enabled=True)
    assert load_settings(tmp_path,robot_ip='r1')['enabled'] is True
    with pytest.raises(ValueError):load_settings(tmp_path,robot_ip='r2')
    with pytest.raises(ValueError):save_settings(tmp_path,robot_ip='r1',enabled='on')


@pytest.mark.asyncio
async def test_runtime_checkbox_off_blocks_auto_but_manual_button_still_recovers(monkeypatch,tmp_path):
    monkeypatch.setenv('SEER_STATUS_CACHE_PATH',str(tmp_path/'seer-controller-status.json'))
    save_settings(tmp_path,robot_ip='192.0.2.40',enabled=False)
    c,wire=make_client(monkeypatch)
    c.motor_recovery.observe()
    assert not c.motor_recovery.active and not motor_writes(wire)
    result=await c.motor_recovery.recover_now()
    assert result['state']=='RECOVERED' and not result['enabled'] and result['source']=='manual'
    assert all(wire.enabled[n] for n in ('Motor','Motor1'))
    assert [b['status'] for api,b in wire.sent if api==6004]==[True,False]
    assert not any(api in (2010,3002,6201,4151) for api,_ in wire.sent)


@pytest.mark.asyncio
async def test_saved_checkbox_is_applied_live_without_adapter_restart(monkeypatch,tmp_path):
    monkeypatch.setenv('SEER_STATUS_CACHE_PATH',str(tmp_path/'seer-controller-status.json'))
    save_settings(tmp_path,robot_ip='192.0.2.40',enabled=False)
    c,wire=make_client(monkeypatch)
    save_settings(tmp_path,robot_ip=c.robot_ip,enabled=True)
    c.motor_recovery.refresh_settings(force=True);c.motor_recovery.observe()
    await c.motor_recovery.task
    assert c._motor_recovery_status['state']=='RECOVERED'


@pytest.mark.asyncio
async def test_unchecking_during_auto_cycle_vetoes_pulse_release_before_wire(monkeypatch,tmp_path):
    monkeypatch.setenv('SEER_STATUS_CACHE_PATH',str(tmp_path/'seer-controller-status.json'))
    save_settings(tmp_path,robot_ip='192.0.2.40',enabled=True)
    c,wire=make_client(monkeypatch)
    request=wire.request
    async def changed(api,body,**kw):
        if int(api)==6004 and body['status'] is False:
            save_settings(tmp_path,robot_ip=c.robot_ip,enabled=False)
        return await request(api,body,**kw)
    wire.request=changed
    c.motor_recovery.observe();await c.motor_recovery.task
    assert not any(b['enable'] for b in motor_writes(wire))
    assert c.motor_recovery.abort_requested and c._motor_recovery_status['state']=='FAILED'




@pytest.mark.asyncio
async def test_manual_54025_disabled_motor_is_enabled_but_never_auto_enabled(monkeypatch):
    c,wire=make_client(monkeypatch)
    wire.alarms=dict(alarm(),errors=[],warnings=[{'code':54025,'desc':'Motor Disable:Motor,'}])
    c.status_service.apply(1050,wire.alarms)
    c.motor_recovery.observe();assert not c.motor_recovery.active
    request=wire.request
    async def clear_warning(api,body,**kw):
        result=await request(api,body,**kw)
        if int(api)==6004 and body['status'] is False:wire.alarms['warnings']=[]
        return result
    wire.request=clear_warning
    result=await c.motor_recovery.recover_now()
    assert result['state']=='RECOVERED'
    assert not motor_writes(wire)
    assert [b['status'] for api,b in wire.sent if api==6004]==[True,False]


@pytest.mark.asyncio
async def test_no_fault_manual_request_never_toggles_healthy_motor(monkeypatch):
    c,wire=make_client(monkeypatch);wire.alarms=dict(alarm(),errors=[])
    assert (await c.motor_recovery.recover_now())['state']=='NO_FAULT'
    assert not motor_writes(wire)


@pytest.mark.parametrize('enabled',[True,False])
def test_real_ui_checkbox_route_persists_and_manual_route_dispatches_only_action(ui,monkeypatch,enabled):
    from web import render
    _,web=ui;runtime=Path(web._seer_member_bindings['seer:R1']['runtime_dir'])
    h=Handler('/seer/motor-recovery/settings')
    form=dict(robot='seer:R1',csrf_token=web._csrf)
    if enabled:form['enabled']='on'
    web._dispatch_post(h,form)
    assert h.response[0]==200 and h.response[1]['ok']
    assert load_settings(runtime,robot_ip='127.0.0.1')['enabled'] is enabled
    page=Handler('/adapter/seer:R1');web._dispatch_get(page)
    assert page.response[0]==200
    html=page.response[1]
    assert 'seer-motor-recovery-panel' in html and '모터 오류 해제 + 활성화' in html
    from html.parser import HTMLParser
    class Check(HTMLParser):
        value=False
        def handle_starttag(self,tag,attrs):
            a=dict(attrs)
            if tag=='input' and a.get('name')=='enabled':self.value='checked' in a
    check=Check();check.feed(html);assert check.value is enabled
    sent=[];monkeypatch.setattr(web,'_post_action',lambda h,key,body:sent.append((key,body)))
    web._dispatch_post(Handler('/seer/motor-recovery/run'),dict(robot='seer:R1',csrf_token=web._csrf))
    assert sent==[('seer:R1',dict(csrf_token=web._csrf,action_type='seerMotorFaultRecover'))]


@pytest.mark.parametrize('path',['settings','run'])
def test_motor_ui_refuses_invalid_csrf_without_writing_or_dispatching(ui,monkeypatch,path):
    _,web=ui;sent=[];monkeypatch.setattr(web,'_post_action',lambda *a:sent.append(a))
    h=Handler('/seer/motor-recovery/'+path)
    web._dispatch_post(h,dict(robot='seer:R1',enabled='on',csrf_token='wrong'))
    assert h.response[0]==403 and not sent


@pytest.mark.asyncio
async def test_real_adapter_manual_action_runs_recovery_with_checkbox_off(monkeypatch):
    from test_camera_bridge_handoff_v19 import adapter_for
    c,wire=make_client(monkeypatch);c.motor_recovery.enabled=False
    adapter=adapter_for(c)
    action=SimpleNamespace(action_id='motor-test',action_type='seerMotorFaultRecover',action_parameters=[])
    result=await adapter._action_registry.execute(action,adapter)
    assert result.status.value=='FINISHED',result.description
    assert c._motor_recovery_status['state']=='RECOVERED'
    assert all(wire.enabled.get(n) is True for n in ('Motor','Motor1'))


