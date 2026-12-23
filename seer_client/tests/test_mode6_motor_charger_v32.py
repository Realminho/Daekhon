"""Mode-6 motor-fault charger retention with fake robot and charger only."""
import asyncio
import threading
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import AsyncMock
import pytest

from seer_client import reapproach_docking as six
from seer_client.dock_charge import DockChargeError, run_dock_charge
from seer_client.mode6_motor_charger_hold import arm, retain_on_motor_fault
from test_motor_recovery_v20 import alarm
from test_motor_io_preserve_v30 import io_case
from test_cp_auto_charge_policy import Charger


def motor_fault(c,code='0x2000'):
    c._controller_alarms=alarm('Motor1-'+code)
    c._motor_fault_present=True
    c._driver_emergency=c._emergency=True
    c._mode3_output_stop_requested=True


def camera_context(monkeypatch):
    from test_mode3_manual_charge_v10 import context
    c,manager,charger=context(monkeypatch,manual=True)
    c._physical_emergency=c._soft_emergency=False
    monkeypatch.setattr(six,'load_plan',lambda *a:dict(version='REAPPROACH_V26',target={},trigger_dz_mm=50.))
    async def goto(name):c._station=c._vda_node=name
    c.navigation.goto_station=goto
    c.wait_navigation_terminal=AsyncMock(return_value={'task_status':4,'target_id':'LM7'})
    async def camera(vehicle,**kw):
        return SimpleNamespace(success=True,phase=six.PHASE if kw['reapproach_probe'] else 'DOCKED')
    return c,manager,charger,camera


@pytest.mark.asyncio
@pytest.mark.parametrize('when',['do2-feedback','start-in-flight','after-start-confirmed'])
async def test_mode6_motor2000_failure_does_not_send_charger_stop_or_do2_off(monkeypatch,when):
    import seer_client.mode3_charger as mode3
    import seer_client.charger_app_manual as app
    c,manager,charger,camera=camera_context(monkeypatch)
    if when=='do2-feedback':
        query=c.io.query
        async def fail_read():
            reply=await query()
            if any(call==(2,True) for call in c.io.calls):motor_fault(c)
            return reply
        c.io.query=fail_read
    elif when=='start-in-flight':
        send=charger.send
        def fail_start(ip,action,**kw):
            reply=send(ip,action,**kw)
            if action=='start_charge':motor_fault(c)
            return reply
        monkeypatch.setattr(app,'send_charger_control',fail_start)
    else:
        start=mode3.start_manual_contact_charger
        async def after_start(*args,**kwargs):
            result=await start(*args,**kwargs)
            motor_fault(c)
            return result
        monkeypatch.setattr(mode3,'start_manual_contact_charger',after_start)
    with pytest.raises(DockChargeError):
        await run_dock_charge(c,landmark='LM7',camera_only=True,dock_mode=six.MODE,
            action_id='six',dock_runner=camera,charging_timeout_s=5.)
    assert 'stop_charge' not in charger.calls
    on=c.io.calls.index((2,True))
    assert (2,False) not in c.io.calls[on+1:]
    assert c._dock_charge_status['mode6_charger_retained_motor_0x2000']
    assert c._mode6_motor_charger_hold['state']=='RETAINED'
    assert c._dock_charge_status['state']=='failed'  # No automatic motion resumption.


@pytest.mark.asyncio
async def test_other_motor_code_keeps_normal_charger_stop_and_do2_off(monkeypatch):
    import seer_client.charger_app_manual as app
    c,manager,charger,camera=camera_context(monkeypatch)
    send=charger.send
    def fail(ip,action,**kw):
        reply=send(ip,action,**kw)
        if action=='start_charge':motor_fault(c,'0x2001')
        return reply
    monkeypatch.setattr(app,'send_charger_control',fail)
    with pytest.raises(DockChargeError):
        await run_dock_charge(c,landmark='LM7',camera_only=True,dock_mode=six.MODE,
            action_id='six',dock_runner=camera,charging_timeout_s=5.)
    assert charger.calls[-1]=='stop_charge' and c.io.calls[-1]==(2,False)
    assert not c._dock_charge_status.get('mode6_charger_retained_motor_0x2000')


@pytest.mark.asyncio
async def test_second_camera_approach_cannot_start_if_do2_never_turns_on(monkeypatch):
    c,manager,charger,camera=camera_context(monkeypatch)
    async def false_io():return {'ret_code':0,'DO':[{'id':2,'status':False,'valid':True}]}
    c.io.query=false_io
    calls=[]
    async def tracked(vehicle,**kw):
        calls.append(kw['reapproach_probe'])
        return await camera(vehicle,**kw)
    with pytest.raises(DockChargeError,match='MODE6_ENTRY_DO2_UNCONFIRMED'):
        await run_dock_charge(c,landmark='LM7',camera_only=True,dock_mode=six.MODE,
            action_id='six',dock_runner=tracked,charging_timeout_s=5.)
    assert calls==[True] and 'start_charge' not in charger.calls


def recovery_context(monkeypatch,*,manual=True,running=False,do2=True):
    import seer_client.charger_app_manual as app
    c,w,actual=io_case(monkeypatch,{2:do2,5:True})
    c.auto_charge.config=replace(c.auto_charge.config,charger_ip='192.0.2.41')
    charger=Charger(manual=manual,current=2 if running else 0)
    monkeypatch.setattr(app,'send_charger_control',charger.send)
    monkeypatch.setattr(app,'read_charger_app_status',charger.read)
    c._dock_charge_status=dict(state='failed',dock_mode=six.MODE,action_id='six')
    c._mode6_return_verified_action='six'
    arm(c,'six',(c.motor_recovery.fault_serial-1,c.motor_recovery.operator_stop_serial))
    assert retain_on_motor_fault(c)
    return c,w,actual,charger


@pytest.mark.asyncio
@pytest.mark.parametrize('manual,running,expected',[(True,True,['start_charge']),(True,False,['start_charge']),
    (False,False,['manual_mode','start_charge'])])
async def test_real_motor_recovery_rechecks_and_restores_charger_start(monkeypatch,manual,running,expected):
    c,w,actual,charger=recovery_context(monkeypatch,manual=manual,running=running)
    c.motor_recovery.observe()
    await asyncio.wait_for(c.motor_recovery.task,5.)
    status=c._motor_recovery_status
    assert status['state']=='RECOVERED',status
    assert status['mode6_charger_hold']['state']=='VERIFIED'
    assert charger.calls==expected and 'stop_charge' not in charger.calls
    assert actual=={2:True,5:True}
    assert not c._driver_emergency
    assert not any(api in (2010,3051,3002,6201,4151) for api,_ in w.sent)
    assert c._dock_charge_status['state']=='failed'
    # A late failure cleanup for this incident still retains START after recovery.
    # Explicit STOP is never treated as failure cleanup, so it must still work.
    from seer_client.mode3_charger import stop_manual_contact_charger
    await stop_manual_contact_charger(c,timeout_s=1.)
    assert charger.calls[-1]=='stop_charge'


@pytest.mark.asyncio
async def test_mode6_do2_on_intent_is_rearmed_after_motor_recovery_even_if_old_feedback_was_off(monkeypatch):
    c,w,actual,charger=recovery_context(monkeypatch,do2=False)
    c.motor_recovery.observe();await c.motor_recovery.task
    assert actual[2] is True and charger.calls==['start_charge']
    assert c._motor_recovery_status['mode6_charger_hold']['state']=='VERIFIED'


@pytest.mark.asyncio
async def test_unreceived_do2_feedback_never_starts_charger_after_motor_recovery(monkeypatch):
    c,w,actual,charger=recovery_context(monkeypatch,do2=False)
    request=w.request
    async def missing(api,body,**kw):
        if int(api)==1013:return {'ret_code':0,'DO':[{'id':5,'status':True,'valid':True}]}
        return await request(api,body,**kw)
    w.request=missing
    c.motor_recovery.observe();await c.motor_recovery.task
    assert not charger.calls
    assert c._motor_recovery_status['state']=='FAILED'
    assert c._motor_recovery_status['io_preservation']['state']=='UNCONFIRMED'


@pytest.mark.asyncio
@pytest.mark.parametrize('signal',['operator','emergency','soft_emc','motion'])
async def test_stop_during_late_start_drains_then_stops_charger(monkeypatch,signal):
    import seer_client.charger_app_manual as app
    c,w,actual,charger=recovery_context(monkeypatch)
    entered,release=threading.Event(),threading.Event()
    send=charger.send
    def delayed(ip,action,**kw):
        if action=='start_charge':
            entered.set();assert release.wait(2.)
        return send(ip,action,**kw)
    monkeypatch.setattr(app,'send_charger_control',delayed)
    c.motor_recovery.observe()
    try:
        async def wait():
            while not entered.is_set():await asyncio.sleep(.005)
        await asyncio.wait_for(wait(),3.)
        if signal=='operator':await c.send_command('stop')
        elif signal=='motion':w.speed['vx']=.02;c._vx=c.position_from_native(.02)
        else:w.safety[signal]=True
        release.set()
        await asyncio.wait_for(c.motor_recovery.task,3.)
    finally:release.set()
    assert c._motor_recovery_status['state']=='FAILED'
    assert charger.calls[-1]=='stop_charge' and charger.current==0
    assert charger.calls.count('start_charge')==1


def test_manual_stop_delegates_while_motor_charger_restore_is_pending():
    from seer_client.webui import _controller_mode3_dock_active
    status=dict(dock_charge={'state':'failed','dock_mode':six.MODE},
        motor_fault_recovery={'mode6_charger_hold':{'state':'RESTORING'}})
    assert _controller_mode3_dock_active(status)
    status['motor_fault_recovery']['mode6_charger_hold']['state']='VERIFIED'
    assert _controller_mode3_dock_active(status) # Explicit STOP must also end a restored retained START.
    status['motor_fault_recovery']['mode6_charger_hold']['state']='CANCELLED'
    assert not _controller_mode3_dock_active(status)


@pytest.mark.asyncio
async def test_mode3_fault_does_not_inherit_mode6_charger_retention(monkeypatch):
    from seer_client.mode3_charger import stop_manual_contact_charger
    c,w,actual,charger=recovery_context(monkeypatch,running=True)
    c._dock_charge_status['dock_mode']='marker_charge_creep'
    await stop_manual_contact_charger(c,timeout_s=1.)
    assert charger.calls==['stop_charge']


@pytest.mark.asyncio
async def test_reused_action_id_does_not_reuse_old_motor_fault_charger_hold(monkeypatch):
    from seer_client.mode3_charger import stop_manual_contact_charger
    c,w,actual,charger=recovery_context(monkeypatch,running=True)
    c._dock_charge_status['started_at']=2.  # Same action id, a new docking run.
    assert not retain_on_motor_fault(c)
    await stop_manual_contact_charger(c,timeout_s=1.)
    assert charger.calls==['stop_charge']


@pytest.mark.asyncio
async def test_adapter_cancel_drains_late_charger_start_then_stops_and_releases_do2(monkeypatch):
    import seer_client.charger_app_manual as app
    from test_mode3_manual_stop_v17 import adapter_for,stop_action
    c,w,actual,charger=recovery_context(monkeypatch)
    adapter=adapter_for(c)
    entered,release=threading.Event(),threading.Event()
    send=charger.send
    def delayed(ip,action,**kw):
        if action=='start_charge':entered.set();assert release.wait(2.)
        return send(ip,action,**kw)
    monkeypatch.setattr(app,'send_charger_control',delayed)
    c.motor_recovery.observe()
    try:
        async def wait():
            while not entered.is_set():await asyncio.sleep(.005)
        await asyncio.wait_for(wait(),3.)
        cancel=asyncio.create_task(adapter._action_registry.execute(stop_action(),adapter))
        await asyncio.sleep(.02)
        release.set()
        result=await asyncio.wait_for(cancel,4.)
    finally:release.set()
    assert result.status.value=='FINISHED'
    assert c._motor_recovery_status['state']=='FAILED'
    assert charger.calls[-1]=='stop_charge' and charger.current==0
    assert actual[2] is False
