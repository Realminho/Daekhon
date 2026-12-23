"""Real API dispatch against a fake controller: owned pulse, timings, bounded retries."""
import asyncio
import time
from dataclasses import replace
import pytest
from seer_client import motor_soft_pulse as pulse
from seer_client import dock_motor_charger_hold as charge_hold
from seer_client.motor_recovery import save_settings,load_settings
from test_motor_io_preserve_v30 import io_case
from test_motor_recovery_v20 import alarm
from test_cp_auto_charge_policy import Charger


def setup(monkeypatch,*,success=1,drop=False,quick=True):
    import seer_client.charger_app_manual as app
    c,w,actual=io_case(monkeypatch,{2:True,5:True},drop=False)
    c.auto_charge.config=replace(c.auto_charge.config,charger_ip='192.0.2.41')
    charger=Charger(manual=True,current=2)
    monkeypatch.setattr(app,'send_charger_control',charger.send)
    monkeypatch.setattr(app,'read_charger_app_status',charger.read)
    c._dock_charge_status=dict(state='success',dock_mode='marker_reapproach',action_id='pulse',started_at=1.)
    charge_hold.arm_session(c,'pulse',(c.motor_recovery.fault_serial-1,c.motor_recovery.operator_stop_serial))
    charge_hold.note_do2_on(c);charge_hold.note_start(c)
    monkeypatch.setattr(pulse,'HOLD_S',.015 if quick else 2.)
    monkeypatch.setattr(pulse,'VERIFY_S',.04);monkeypatch.setattr(pulse,'POLL_S',.003)
    old=w.request
    w.pulses=[];w.on_event=asyncio.Event();w.check_release=None
    async def wire(api,body,**kw):
        if int(api)==6004:
            if body['status'] is False and w.check_release:w.check_release()
            preflight=kw.get('before_send');veto=preflight() if preflight else None
            if veto is not None:return veto
            w.sent.append((6004,dict(body)));w.pulses.append((body['status'],time.monotonic()))
            w.safety['soft_emc']=body['status']
            if body['status']:
                w.enabled={'Motor':False,'Motor1':False};w.on_event.set()
                if drop:actual.update({2:False,5:False});charger.current=0
            elif sum(not on for on,_ in w.pulses)>=success:
                w.alarms=dict(alarm(),errors=[]);w.enabled={'Motor':True,'Motor1':True}
            else:w.enabled={'Motor':True,'Motor1':False}
            return {'ret_code':0}
        return await old(api,body,**kw)
    w.request=wire
    return c,w,actual,charger


@pytest.mark.asyncio
@pytest.mark.parametrize('success',[1,2,3])
async def test_retries_until_real_motor_and_driver_clear_up_to_three(monkeypatch,success):
    c,w,actual,charger=setup(monkeypatch,success=success,drop=True)
    c.motor_recovery.observe();await asyncio.wait_for(c.motor_recovery.task,3.)
    s=c._motor_recovery_status
    assert s['state']=='RECOVERED',s
    assert s['attempt']==success and s['max_attempts']==3
    assert [on for on,_ in w.pulses]==[True,False]*success
    assert actual=={2:True,5:True} and charger.calls==['start_charge']
    assert not c._soft_emergency and not c._driver_emergency
    assert not any(api in {6201,4151,2010,3051,3002} for api,_ in w.sent)
    assert not c._motor_recovery_hold and c._dock_charge_status['state']=='success'


@pytest.mark.asyncio
async def test_real_two_second_hold_and_no_duplicate_start_if_charger_is_running(monkeypatch):
    c,w,actual,charger=setup(monkeypatch,quick=False)
    c.motor_recovery.observe();await asyncio.wait_for(c.motor_recovery.task,4.)
    assert c._motor_recovery_status['state']=='RECOVERED'
    assert w.pulses[1][1]-w.pulses[0][1]>=2.
    assert not charger.calls and actual=={2:True,5:True}


@pytest.mark.asyncio
async def test_ten_second_verification_policy_and_exhaustion_has_no_fourth_attempt(monkeypatch):
    assert pulse.ATTEMPTS==3 and pulse.VERIFY_S==15. and pulse.HOLD_S==5. and pulse.INITIAL_DELAY_S==5.
    c,w,actual,charger=setup(monkeypatch,success=99)
    c.motor_recovery.observe();await asyncio.wait_for(c.motor_recovery.task,3.)
    s=c._motor_recovery_status
    assert s['state']=='FAILED' and 'PULSE_RETRY_EXHAUSTED' in s['failure']['reason']
    assert len(w.pulses)==6 and len(s['attempt_history'])==3 and c._motor_recovery_hold
    assert not c._soft_emergency and charger.calls==[]
    assert all(not body.get('status') is False for api,body in w.sent if api==6001)
    before=list(w.pulses)
    c.motor_recovery.observe();await asyncio.sleep(.02)
    assert w.pulses==before


@pytest.mark.asyncio
@pytest.mark.parametrize('flag',['emergency','soft_emc'])
async def test_existing_physical_or_operator_software_stop_is_never_released(monkeypatch,flag):
    c,w,actual,charger=setup(monkeypatch)
    w.safety[flag]=True;c.status_service.apply(1012,w.safety)
    c.motor_recovery.observe();await c.motor_recovery.task
    if flag=='soft_emc':
        assert c._motor_recovery_status['state']=='RECOVERED'
        assert [on for on,_ in w.pulses]==[False] and w.safety[flag] is False
    else:
        assert c._motor_recovery_status['state']=='FAILED'
        assert not w.pulses and w.safety[flag] is True
    assert not any(api in {6201,4151} for api,_ in w.sent)


@pytest.mark.asyncio
@pytest.mark.parametrize('stop',['operator','physical','motion','auto-off','other-motor'])
async def test_new_stop_during_our_pulse_prevents_automatic_release(monkeypatch,tmp_path,stop):
    c,w,actual,charger=setup(monkeypatch,quick=False)
    c.motor_recovery.observe()
    await asyncio.wait_for(w.on_event.wait(),1.)
    if stop=='operator':await c.send_command('stop')
    elif stop=='physical':w.safety['emergency']=True
    elif stop=='motion':w.speed['vx']=.02
    elif stop=='other-motor':w.alarms=alarm('Motor-0x2001')
    else:
        r=c.motor_recovery;r.settings_path=tmp_path/'seer-motor-recovery-settings.json'
        save_settings(tmp_path,robot_ip=c.robot_ip,enabled=False)
    await asyncio.wait_for(c.motor_recovery.task,3.)
    released=stop in {'physical','auto-off','other-motor'}
    assert [on for on,_ in w.pulses]==([True,False] if released else [True])
    assert w.safety['soft_emc'] is (not released) and c._motor_recovery_hold
    assert c._motor_recovery_status['state']=='FAILED'
    assert not any(api in {6201,4151,2010,3002} for api,_ in w.sent)


@pytest.mark.asyncio
async def test_last_send_guard_vetoes_release_if_physical_stop_arrives_in_connection_queue(monkeypatch):
    c,w,actual,charger=setup(monkeypatch)
    def late_stop():
        w.safety['emergency']=True;c.status_service.apply(1012,w.safety)
    w.check_release=late_stop
    c.motor_recovery.observe();await c.motor_recovery.task
    assert [on for on,_ in w.pulses]==[True,False] and w.safety['soft_emc'] is False
    assert w.safety['emergency'] is True and c._motor_recovery_status['state']=='FAILED'
    assert 'PHYSICAL_STOP_REMAINS' in c._motor_recovery_status['failure']['reason']


@pytest.mark.asyncio
async def test_cancel_during_hold_never_runs_release_in_finally(monkeypatch):
    c,w,actual,charger=setup(monkeypatch,quick=False)
    c.motor_recovery.observe();await w.on_event.wait();c.motor_recovery.task.cancel()
    with pytest.raises(asyncio.CancelledError):await c.motor_recovery.task
    assert [on for on,_ in w.pulses]==[True,False] and w.safety['soft_emc'] is False


def test_settings_default_to_requested_pulse_policy_and_keep_opt_in(monkeypatch,tmp_path):
    monkeypatch.delenv('SEER_MOTOR_RECOVERY_STRATEGY',raising=False)
    assert load_settings(tmp_path,robot_ip='r1')==dict(enabled=False,strategy='soft_estop_pulse')
    save_settings(tmp_path,robot_ip='r1',enabled=True)
    assert load_settings(tmp_path,robot_ip='r1')['strategy']=='soft_estop_pulse'


@pytest.mark.asyncio
async def test_only_exact_motor_2000_can_start_new_pulse(monkeypatch):
    c,w,actual,charger=setup(monkeypatch)
    w.alarms=alarm('Motor1-0x2001');c.status_service.apply(1050,w.alarms)
    c.motor_recovery.observe()
    assert c.motor_recovery.task is None and not w.pulses


@pytest.mark.asyncio
async def test_legacy_saved_checkbox_migrates_to_pulse_default_and_recovers(monkeypatch,tmp_path):
    import json
    c,w,actual,charger=setup(monkeypatch)
    monkeypatch.delenv('SEER_MOTOR_RECOVERY_STRATEGY',raising=False)
    r=c.motor_recovery;r.settings_path=tmp_path/'seer-motor-recovery-settings.json'
    r.settings_path.write_text(json.dumps(dict(schema=1,robot_ip=c.robot_ip,enabled=True)),encoding='utf-8')
    r.refresh_settings(force=True)
    assert r.strategy=='soft_estop_pulse'
    r.observe();await r.task
    assert c._motor_recovery_status['state']=='RECOVERED' and len(w.pulses)==2


@pytest.mark.asyncio
async def test_manual_recovery_with_auto_checkbox_off_uses_same_guarded_pulse(monkeypatch,tmp_path):
    c,w,actual,charger=setup(monkeypatch)
    save_settings(tmp_path,robot_ip=c.robot_ip,enabled=False)
    c.motor_recovery.settings_path=tmp_path/'seer-motor-recovery-settings.json'
    c.motor_recovery.refresh_settings(force=True)
    assert not c.motor_recovery.enabled
    result=await c.motor_recovery.recover_now()
    assert result['state']=='RECOVERED' and result['source']=='manual' and len(w.pulses)==2


@pytest.mark.asyncio
async def test_read_only_timeout_during_verification_requeries_within_same_ten_second_window(monkeypatch):
    c,w,actual,charger=setup(monkeypatch)
    request=w.request;failed=[]
    async def flaky(api,body,**kw):
        if int(api)==1050 and len(w.pulses)==2 and not failed:
            failed.append(True);raise TimeoutError('fake read delay')
        return await request(api,body,**kw)
    w.request=flaky
    c.motor_recovery.observe();await c.motor_recovery.task
    assert failed and c._motor_recovery_status['state']=='RECOVERED'
    assert len(w.pulses)==2


@pytest.mark.asyncio
async def test_rejected_soft_stop_write_is_not_reported_as_confirmed_release(monkeypatch):
    c,w,actual,charger=setup(monkeypatch)
    request=w.request
    async def rejected(api,body,**kw):
        if int(api)==6004:return {'ret_code':7,'err_msg':'fake rejection'}
        return await request(api,body,**kw)
    w.request=rejected
    c.motor_recovery.observe();await c.motor_recovery.task
    assert c._motor_recovery_status['state']=='FAILED' and c._motor_recovery_hold
    assert 'fake rejection' in str(c._motor_recovery_status['failure']) and not w.pulses


def test_new_default_ui_describes_two_second_ten_second_three_attempt_policy(monkeypatch,tmp_path):
    from seer_client.motor_recovery_ui import render_panel
    monkeypatch.delenv('SEER_MOTOR_RECOVERY_STRATEGY',raising=False)
    html=render_panel(key='seer:R1',runtime=tmp_path,robot_ip='r1',csrf='test',status={})
    assert '5초 대기' in html and 'ON 5초' in html and '15초 안정화' in html and '총3회' in html
    assert 'emergency/driver_emc 동반 ON은 소프트 OFF를 막지 않습니다' in html


@pytest.mark.asyncio
async def test_operator_software_stop_during_hold_is_not_automatically_released(monkeypatch):
    c,w,actual,charger=setup(monkeypatch,quick=False)
    c.motor_recovery.observe();await w.on_event.wait()
    await c.set_soft_emergency(True) # An independent operator request takes ownership.
    await asyncio.wait_for(c.motor_recovery.task,3.)
    assert [on for on,_ in w.pulses]==[True,True]
    assert w.safety['soft_emc'] is True and c._motor_recovery_status['state']=='FAILED'


@pytest.mark.asyncio
async def test_manual_motor_disable_after_cleared_2000_uses_same_pulse_without_clear_enable(monkeypatch):
    c,w,actual,charger=setup(monkeypatch)
    w.alarms=dict(alarm(),errors=[])
    c.status_service.apply(1050,w.alarms)
    result=await c.motor_recovery.recover_now()
    assert result['state']=='RECOVERED' and [on for on,_ in w.pulses]==[True,False]
    assert not any(api in {6201,4151,2010,3002} for api,_ in w.sent)


def test_old_recovery_entrypoints_and_strategy_override_are_removed(monkeypatch,tmp_path):
    import inspect,json
    from seer_client.motor_recovery import SeerMotorRecovery
    monkeypatch.setenv('SEER_MOTOR_RECOVERY_STRATEGY','clear_enable')
    (tmp_path/'seer-motor-recovery-settings.json').write_text(json.dumps(dict(schema=1,
        robot_ip='r1',enabled=True,strategy='clear_enable')),encoding='utf-8')
    assert load_settings(tmp_path,robot_ip='r1')['strategy']=='soft_estop_pulse'
    for name in ('_recover','_recover_attempt','_retry_precheck','_cleanup'):
        assert not hasattr(SeerMotorRecovery,name)
    source=inspect.getsource(SeerMotorRecovery)
    assert "'set_motor'" not in source and "'clear_motor_fault'" not in source


@pytest.mark.asyncio
async def test_automatic_and_manual_requests_cannot_start_two_recovery_workers(monkeypatch):
    from seer_client.motor_recovery import MotorRecoveryError
    c,w,actual,charger=setup(monkeypatch,quick=False)
    c.motor_recovery.observe();first=c.motor_recovery.task
    await w.on_event.wait()
    for _ in range(3):c.motor_recovery.observe()
    with pytest.raises(MotorRecoveryError,match='이미 실행 중'):await c.motor_recovery.recover_now()
    assert c.motor_recovery.task is first
    await asyncio.wait_for(first,4.)
    assert [on for on,_ in w.pulses]==[True,False]
