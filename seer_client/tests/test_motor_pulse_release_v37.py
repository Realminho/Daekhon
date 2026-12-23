"""Reproduce emergency=True coupled with our own software EMC, offline only."""
import asyncio
import time
import pytest
from test_motor_soft_pulse_v35 import setup
from test_motor_recovery_v20 import alarm


def coupled(monkeypatch,*,existing=False):
    c,w,actual,charger=setup(monkeypatch)
    request=w.request
    async def request_with_emergency(api,body,**kw):
        if int(api)==6004:
            # Raw emergency follows soft output on this installation.
            # Set the status before the recovery's next API1012 read.
            result=await request(api,body,**kw)
            w.safety['emergency']=w.safety['soft_emc']
            return result
        return await request(api,body,**kw)
    w.request=request_with_emergency
    if existing:
        w.safety.update(emergency=True,driver_emc=True,soft_emc=True)
        c.status_service.apply(1012,w.safety)
    return c,w,actual,charger


@pytest.mark.asyncio
@pytest.mark.parametrize('manual',[False,True])
async def test_emergency_and_driver_true_from_our_soft_on_do_not_block_soft_off(monkeypatch,manual):
    c,w,actual,charger=coupled(monkeypatch)
    if manual:
        c.motor_recovery.enabled=False
        await c.motor_recovery.recover_now()
    else:c.motor_recovery.observe();await c.motor_recovery.task
    s=c._motor_recovery_status
    assert s['state']=='RECOVERED',s
    assert [on for on,_ in w.pulses]==[True,False]
    assert w.safety['emergency'] is w.safety['soft_emc'] is w.safety['driver_emc'] is False
    assert not c._robot_safety['motor_error'] and not c._motor_recovery_hold
    assert actual=={2:True,5:True} and charger.calls==[]
    assert not any(a in {4151,6201,2010,3002} for a,_ in w.sent)


@pytest.mark.asyncio
@pytest.mark.parametrize('manual',[False,True])
async def test_preexisting_soft_true_at_recovery_entry_is_turned_off_without_reassert_on(monkeypatch,manual):
    c,w,actual,charger=coupled(monkeypatch,existing=True)
    if manual:await c.motor_recovery.recover_now()
    else:c.motor_recovery.observe();await c.motor_recovery.task
    assert c._motor_recovery_status['state']=='RECOVERED'
    assert [on for on,_ in w.pulses]==[False]
    assert w.safety['emergency'] is w.safety['soft_emc'] is False


@pytest.mark.asyncio
async def test_manual_no_alarm_but_remaining_soft_emc_still_sends_only_soft_off(monkeypatch):
    c,w,actual,charger=coupled(monkeypatch,existing=True)
    w.alarms=dict(alarm(),errors=[]);c.status_service.apply(1050,w.alarms)
    s=await c.motor_recovery.recover_now()
    assert s['state']=='RECOVERED' and [on for on,_ in w.pulses]==[False]


@pytest.mark.asyncio
async def test_soft_off_is_retried_and_actual_false_required(monkeypatch):
    c,w,actual,charger=coupled(monkeypatch);request=w.request;off=[]
    async def delayed_off(api,body,**kw):
        if int(api)==6004 and body['status'] is False:
            off.append(1)
            if len(off)<3:
                before=kw.get('before_send');veto=before() if before else None
                if veto is not None:return veto
                w.sent.append((6004,dict(body)));return {'ret_code':0}
        return await request(api,body,**kw)
    w.request=delayed_off
    c.motor_recovery.observe();await c.motor_recovery.task
    assert c._motor_recovery_status['state']=='RECOVERED' and len(off)==3
    assert len(c._motor_recovery_status['soft_release_attempts'])==3


@pytest.mark.asyncio
async def test_real_physical_input_can_remain_true_after_soft_off_and_is_not_overridden(monkeypatch):
    c,w,actual,charger=coupled(monkeypatch,existing=True);request=w.request
    async def physical(api,body,**kw):
        result=await request(api,body,**kw)
        if int(api)==6004 and body['status'] is False:w.safety['emergency']=True
        return result
    w.request=physical
    c.motor_recovery.observe();await c.motor_recovery.task
    assert [on for on,_ in w.pulses]==[False] and w.safety['soft_emc'] is False
    assert w.safety['emergency'] is True and c._emergency
    assert c._motor_recovery_status['state']=='FAILED' and c._motor_recovery_hold
    assert not any(a in {4151,6201,2010,3002,6001} for a,_ in w.sent)


@pytest.mark.asyncio
async def test_user_soft_stop_while_off_is_queued_is_still_not_automatically_released(monkeypatch):
    c,w,actual,charger=coupled(monkeypatch)
    def user_stop():
        # Simulate an independent UI task changing ownership at the wire lock.
        c.motor_recovery.operator_stop_serial+=1
        c.motor_recovery.abort_requested=True
    w.check_release=user_stop
    c.motor_recovery.observe();await c.motor_recovery.task
    assert [on for on,_ in w.pulses]==[True]
    assert w.safety['soft_emc'] is True and c._motor_recovery_status['state']=='FAILED'


@pytest.mark.asyncio
async def test_live_motor_fault_indicator_does_not_reuse_failed_recovery_hold(monkeypatch):
    c,w,actual,charger=coupled(monkeypatch)
    c._motor_recovery_hold=True
    c.status_service.apply(1050,dict(alarm(),errors=[]))
    assert c._robot_safety['motor_error'] is False and c._robot_safety['motor_recovery_hold'] is True
    # Missing/partial status is not proof of clearance.
    c.status_service.apply(1050,alarm())
    c.status_service.apply(1050,{'warnings':[]})
    assert c._robot_safety['motor_error'] is True


@pytest.mark.asyncio
async def test_external_recovery_clears_software_hold_via_readback_without_any_reset(monkeypatch):
    c,w,actual,charger=coupled(monkeypatch)
    c._motor_recovery_hold=True;c.motor_recovery.enabled=False
    w.enabled={'Motor':True,'Motor1':True}
    w.safety.update(emergency=False,driver_emc=False,soft_emc=False)
    c.status_service.apply(1050,dict(alarm(),errors=[]));w.alarms=dict(alarm(),errors=[])
    c.motor_recovery.observe();await c.motor_recovery.task
    assert c._motor_recovery_status['state']=='RECOVERED' and not c._motor_recovery_hold
    assert not any(a in {4151,6201,6004,6001,2000,3003,2010} for a,_ in w.sent)
    assert not c._robot_safety['motor_error']


@pytest.mark.asyncio
async def test_coupled_emergency_during_pulse_restores_do2_do5_and_charger_after_real_clear(monkeypatch):
    c,w,actual,charger=coupled(monkeypatch)
    request=w.request
    async def drop(api,body,**kw):
        result=await request(api,body,**kw)
        if int(api)==6004 and body['status']:
            actual.update({2:False,5:False});charger.current=0;c._charging=False
        return result
    w.request=drop
    c.motor_recovery.observe();await c.motor_recovery.task
    assert c._motor_recovery_status['state']=='RECOVERED'
    assert actual=={2:True,5:True} and charger.calls==['start_charge']


@pytest.mark.asyncio
@pytest.mark.parametrize('do2_lost,charge_lost',[(True,False),(False,True),(True,True)])
async def test_after_recovery_lost_charge_or_do2_is_restored_without_repeating_pulse(monkeypatch,do2_lost,charge_lost):
    from seer_client.motor_charge_watch import tick
    c,w,actual,charger=coupled(monkeypatch)
    c.motor_recovery.observe();await c.motor_recovery.task
    if do2_lost:actual[2]=False
    c._charging=not charge_lost
    if charge_lost:charger.current=0
    before=len(w.pulses)
    await tick(c.motor_recovery)
    assert actual[2] is True and charger.current==2 and len(w.pulses)==before
    assert charger.calls==(['start_charge'] if charge_lost or do2_lost else [])
    assert c._motor_recovery_status['charge_maintenance']['state']=='VERIFIED'
    # Actual charger readback prevents repeated START before battery status catches up.
    c.motor_recovery._charge_watch_at=-float('inf');await tick(c.motor_recovery)
    assert charger.calls==(['start_charge'] if charge_lost or do2_lost else [])


@pytest.mark.asyncio
@pytest.mark.parametrize('ending',['high_soc','departure','operator','physical','soft','driver','blocked','new_session'])
async def test_normal_termination_or_safety_never_restarts_lost_charging(monkeypatch,ending):
    from dataclasses import replace
    from seer_client.motor_charge_watch import tick
    c,w,actual,charger=coupled(monkeypatch)
    # High SOC uses WebUI's normal STOP/AUTO wire, whereas recovery uses the
    # charger_app_manual alias. Both must remain offline and observable.
    monkeypatch.setattr('seer_client.webui.send_charger_control',charger.send)
    monkeypatch.setattr('seer_client.webui.read_charger_app_status',charger.read)
    c.motor_recovery.observe();await c.motor_recovery.task
    actual[2]=False;charger.current=0;c._charging=False
    if ending=='high_soc':c.auto_charge.config=replace(c.auto_charge.config,enabled=True,high_soc=80.);c._battery=80.
    elif ending=='departure':c.auto_charge._external_departure_override=True
    elif ending=='operator':c.motor_recovery.external_stop()
    elif ending=='new_session':c._dock_charge_status['action_id']='different-request'
    elif ending=='blocked':c._blocked=True
    else:setattr(c,{'physical':'_physical_emergency','soft':'_soft_emergency','driver':'_driver_emergency'}[ending],True)
    await tick(c.motor_recovery)
    assert actual[2] is False and 'start_charge' not in charger.calls and charger.current==0


@pytest.mark.asyncio
async def test_monitor_keeps_checking_after_recovery_and_restores_a_later_drop(monkeypatch):
    c,w,actual,charger=coupled(monkeypatch)
    c.motor_recovery.start()
    async def wait_for(predicate):
        while not predicate():await asyncio.sleep(.01)
    try:
        await asyncio.wait_for(wait_for(lambda:c._motor_recovery_status['state']=='RECOVERED'),2.)
        previous_check=c._motor_recovery_status.get('charge_maintenance',{}).get('updated_at',0)
        actual[2]=False;charger.current=0;c._charging=False
        await asyncio.wait_for(wait_for(lambda:actual[2] is True and
            c._motor_recovery_status.get('charge_maintenance',{}).get('state')=='VERIFIED' and
            c._motor_recovery_status['charge_maintenance'].get('updated_at',0)>previous_check),3.)
        assert actual[2] is True and charger.current==2 and charger.calls==['start_charge']
    finally:await c.motor_recovery.close()


@pytest.mark.asyncio
async def test_operator_stop_vetoes_delayed_watchdog_do2_restore_at_the_wire(monkeypatch):
    from seer_client.motor_charge_watch import tick
    c,w,actual,charger=coupled(monkeypatch)
    c.motor_recovery.observe();await c.motor_recovery.task
    actual[2]=False;c._charging=True
    request=w.request;queued,release=asyncio.Event(),asyncio.Event()
    async def delayed(api,body,**kw):
        if int(api)==6001 and body.get('id')==2 and body.get('status') is True:
            queued.set();await release.wait()
        return await request(api,body,**kw)
    w.request=delayed
    task=asyncio.create_task(tick(c.motor_recovery))
    await asyncio.wait_for(queued.wait(),1.)
    await c.send_command('stop')
    release.set();await task
    assert actual[2] is False and charger.calls==[]
