"""All docking modes retain requested charging power for exact motor 0x2000 only."""
import asyncio
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import AsyncMock
import pytest
from seer_client import dock_motor_charger_hold as hold
from seer_client.dock_charge import run_dock_charge,DockChargeError
from test_mode6_motor_charger_v32 import motor_fault
from test_mode3_manual_charge_v10 import context
from test_motor_io_preserve_v30 import io_case
from test_cp_auto_charge_policy import Charger

MODES=['classic','marker','marker_charge_creep','marker_pin_insert','marker_two_stage','marker_reapproach','marker_heading_align']


@pytest.mark.asyncio
@pytest.mark.parametrize('mode',MODES)
async def test_real_docking_failure_preserves_started_charger_and_requested_do2(monkeypatch,mode):
    import seer_client.charger_app_manual as app
    import seer_client.two_stage_docking as five
    import seer_client.reapproach_docking as six
    import seer_client.heading_docking as seven
    c,manager,charger=context(monkeypatch,manual=True)
    c._physical_emergency=c._soft_emergency=False
    c._station=c._vda_node='ENTRY';c._map_nodes['ENTRY']=(0.,0.,0.)
    monkeypatch.setattr(five,'load_plan',lambda *a,**kw:dict(speed_cap_mps=.005))
    monkeypatch.setattr(six,'load_plan',lambda *a:dict(version='REAPPROACH_V26',target={},trigger_dz_mm=50.))
    monkeypatch.setattr(seven,'load_plan',lambda *a:seven.checked(0.))
    async def heading(*a,**kw):kw['diagnostics']['heading_alignment_verified']=True
    monkeypatch.setattr(seven,'align',heading)
    async def go(name):c._station=c._vda_node=name
    c.navigation.goto_station=go
    c.wait_navigation_terminal=AsyncMock(return_value=dict(task_status=4,target_id='ENTRY'))
    send=charger.send
    def start_fault(ip,action,**kw):
        reply=send(ip,action,**kw)
        if action=='start_charge' and mode not in {'marker_charge_creep','marker_heading_align'}:motor_fault(c)
        return reply
    monkeypatch.setattr(app,'send_charger_control',start_fault)
    if mode in {'marker_charge_creep','marker_heading_align'}:
        query=c.io.query
        async def fault_after_do():
            reply=await query()
            if (2,True) in c.io.calls:motor_fault(c)
            return reply
        c.io.query=fault_after_do
    async def camera(vehicle,**kw):
        if mode in {'classic','marker'}:
            charger.current=2 # Existing charger is running, independent of the old camera algorithms.
            motor_fault(c)
            raise RuntimeError('MOTOR_RECOVERY_STOP: motor fault')
        return SimpleNamespace(success=True,phase=six.PHASE if kw.get('reapproach_probe') else 'DOCKED')
    with pytest.raises(DockChargeError):
        await run_dock_charge(c,landmark='ENTRY',dock_mode=mode,post_charge_target_dz_mm=-19.5,
            post_charge_push_speed_mps=.005,dock_runner=camera,action_id='all-modes')
    assert c._dock_charge_status['state']=='failed'
    assert charger.current==2 and 'stop_charge' not in charger.calls
    on=c.io.calls.index((2,True))
    assert (2,False) not in c.io.calls[on+1:]
    assert c._dock_charge_status['do2_retained_motor_0x2000']
    assert not c._dock_charge_status.get('post_charge_push_completed')
    assert (5,True) not in c.io.calls # Charger retention is never docking-completion proof.


def recovery_case(monkeypatch,mode,*,do2=True,requested_do=True,requested_start=True):
    import seer_client.charger_app_manual as app
    c,w,actual=io_case(monkeypatch,{2:do2,5:False})
    c.auto_charge.config=replace(c.auto_charge.config,charger_ip='192.0.2.41')
    charger=Charger(manual=True,current=0)
    monkeypatch.setattr(app,'send_charger_control',charger.send)
    monkeypatch.setattr(app,'read_charger_app_status',charger.read)
    c._dock_charge_status=dict(state='failed',dock_mode='marker_charge_creep' if mode=='marker_heading_align' else mode,
        requested_dock_mode=mode,action_id='all-modes',started_at=1.)
    token=(c.motor_recovery.fault_serial-1,c.motor_recovery.operator_stop_serial)
    hold.arm_session(c,'all-modes',token)
    if requested_do:hold.note_do2_on(c)
    if requested_start:hold.note_start(c)
    assert hold.retain_on_motor_fault(c)
    return c,w,actual,charger


@pytest.mark.asyncio
@pytest.mark.parametrize('mode',MODES)
async def test_real_recovery_restores_power_without_motion_or_do5_completion(monkeypatch,mode):
    c,w,actual,charger=recovery_case(monkeypatch,mode,do2=False)
    c.motor_recovery.observe();await asyncio.wait_for(c.motor_recovery.task,5.)
    assert c._motor_recovery_status['state']=='RECOVERED'
    assert c._motor_recovery_status['dock_motor_charger_hold']['state']=='VERIFIED'
    assert actual=={2:True,5:False} and charger.calls==['start_charge']
    assert not any(api in {2010,3051,3002,6201,4151} for api,_ in w.sent)
    assert c._dock_charge_status['state']=='failed'
    # Slow dock cleanup after a fast motor recovery must not stop the restored START.
    from seer_client.mode3_charger import stop_manual_contact_charger
    await stop_manual_contact_charger(c,timeout_s=1.,failure_cleanup=True)
    assert charger.calls==['start_charge']


@pytest.mark.asyncio
async def test_early_start_retains_do2_off_until_its_original_phase(monkeypatch):
    c,w,actual,charger=recovery_case(monkeypatch,'marker_charge_creep',do2=False,requested_do=False)
    c.motor_recovery.observe();await c.motor_recovery.task
    assert actual[2] is False and charger.calls==['start_charge']
    assert (6001,{'id':2,'status':True}) not in w.sent


@pytest.mark.asyncio
@pytest.mark.parametrize('ending',['physical','soft','blocked','departure','high_soc','operator','other-code'])
async def test_other_termination_conditions_override_retention(monkeypatch,ending):
    c,w,actual,charger=recovery_case(monkeypatch,'marker_charge_creep')
    if ending=='physical':c._physical_emergency=True
    elif ending=='soft':c._soft_emergency=True
    elif ending=='blocked':c._blocked=True
    elif ending=='departure':c.auto_charge._external_departure_override=True
    elif ending=='high_soc':
        c.auto_charge.config=replace(c.auto_charge.config,enabled=True)
        c._battery=c.auto_charge.config.high_soc
    elif ending=='operator':c.motor_recovery.operator_stop_serial+=1
    else:
        from test_motor_recovery_v20 import alarm
        c._controller_alarms=alarm('Motor1-0x2001')
    assert not hold.retain_on_motor_fault(c)
    from seer_client.mode3_charger import stop_manual_contact_charger
    await stop_manual_contact_charger(c,timeout_s=1.,failure_cleanup=True)
    assert charger.calls==['stop_charge']


@pytest.mark.asyncio
async def test_explicit_stop_is_not_a_fault_cleanup(monkeypatch):
    c,w,actual,charger=recovery_case(monkeypatch,'marker_charge_creep')
    from seer_client.mode3_charger import stop_manual_contact_charger
    await stop_manual_contact_charger(c,timeout_s=1.)
    assert charger.calls==['stop_charge']


@pytest.mark.asyncio
async def test_auto_policy_does_not_convert_motor_fault_to_do2_off_or_charger_auto(monkeypatch):
    c,w,actual,charger=recovery_case(monkeypatch,'marker_charge_creep')
    await c.auto_charge.tick()
    assert charger.calls==[] and actual[2] is True
    assert '0x2000' in c.auto_charge._decision_reason


def test_a_new_run_or_unrequested_phase_cannot_reuse_old_power_intent(monkeypatch):
    c,w,actual,charger=recovery_case(monkeypatch,'marker_charge_creep')
    c._dock_charge_status['started_at']=2.
    assert not hold.retain_on_motor_fault(c)
    hold.arm_session(c,'all-modes',(c.motor_recovery.fault_serial,c.motor_recovery.operator_stop_serial))
    assert not hold.retain_on_motor_fault(c)


def test_new_exact_incident_during_retained_charge_remains_scoped_to_current_session(monkeypatch):
    c,w,actual,charger=recovery_case(monkeypatch,'marker_charge_creep')
    c.motor_recovery.fault_serial+=1
    assert hold.retain_on_motor_fault(c)
    assert c._dock_motor_charger_hold['fault_serial']==c.motor_recovery.fault_serial


@pytest.mark.asyncio
async def test_displayed_motor_recovery_stop_is_specific_and_never_asserts_do5(monkeypatch):
    from test_mode3_manual_charge_v10 import run
    c,manager,charger=context(monkeypatch,manual=True)
    c._physical_emergency=c._soft_emergency=False
    async def fault(*a,**kw):
        motor_fault(c)
        c._charging=True # A charging report alone is not completion of the endpoint.
        raise RuntimeError('MOTOR_RECOVERY_STOP: 52135 감지로 현재 접촉 전진 종료 · 새 요청 필요')
    c.move_straight_imu_mm=fault
    with pytest.raises(DockChargeError):await run(c)
    assert c._dock_charge_status['error_code']=='MOTOR_RECOVERY_STOP'
    assert charger.calls==['start_charge'] and [call for call in c.io.calls if call[0]==2][-1]==(2,True)
    assert not manager._dock_charge_verified and (5,True) not in c.io.calls


@pytest.mark.asyncio
async def test_high_soc_ends_retention_and_cannot_restore_saved_on(monkeypatch):
    c,w,actual,charger=recovery_case(monkeypatch,'marker_charge_creep')
    c.motor_recovery.outputs.begin()
    c.auto_charge.config=replace(c.auto_charge.config,enabled=True)
    c._battery=c.auto_charge.config.high_soc
    hold.restore_do2_intent(c,c.motor_recovery.outputs)
    assert c._dock_motor_charger_hold['state']=='CANCELLED'
    assert c.motor_recovery.outputs.targets[2] is False


@pytest.mark.asyncio
@pytest.mark.parametrize('mode',['marker_charge_creep','marker_two_stage','marker_heading_align','classic'])
async def test_adapter_stop_after_recovery_ends_retained_power_for_every_mode(monkeypatch,mode):
    from test_mode3_manual_stop_v17 import adapter_for,stop_action
    c,w,actual,charger=recovery_case(monkeypatch,mode)
    c.motor_recovery.observe();await c.motor_recovery.task
    adapter=adapter_for(c)
    result=await adapter._action_registry.execute(stop_action(),adapter)
    assert result.status.value=='FINISHED',result.description
    assert c._dock_motor_charger_hold['state']=='CANCELLED'
    assert actual[2] is False and charger.calls[-1]=='stop_charge'


@pytest.mark.asyncio
@pytest.mark.parametrize('signal',['operator','physical','soft','motion'])
async def test_late_restoration_start_is_drained_before_interruption_stop(monkeypatch,signal):
    import threading
    import seer_client.charger_app_manual as app
    c,w,actual,charger=recovery_case(monkeypatch,'marker_charge_creep')
    entered,release=threading.Event(),threading.Event();send=charger.send
    def delayed(ip,action,**kw):
        if action=='start_charge':entered.set();assert release.wait(2.)
        return send(ip,action,**kw)
    monkeypatch.setattr(app,'send_charger_control',delayed)
    c.motor_recovery.observe()
    try:
        async def wait():
            while not entered.is_set():await asyncio.sleep(.005)
        await asyncio.wait_for(wait(),3.)
        if signal=='operator':await c.send_command('stop')
        elif signal=='motion':w.speed['vx']=.02;c._vx=c.position_from_native(.02)
        else:w.safety['emergency' if signal=='physical' else 'soft_emc']=True
        release.set();await asyncio.wait_for(c.motor_recovery.task,3.)
    finally:release.set()
    assert charger.calls[-1]=='stop_charge' and charger.calls.count('start_charge')==1
    assert c._motor_recovery_status['state']=='FAILED'


@pytest.mark.asyncio
@pytest.mark.parametrize('auto_enabled,drop_charger',[(False,False),(False,True),(True,False),(True,True)])
async def test_late_motor_fault_after_success_keeps_mode6_do2_do5_and_charger(monkeypatch,auto_enabled,drop_charger):
    import seer_client.charger_app_manual as app
    from test_motor_recovery_v20 import alarm
    c,w,actual=io_case(monkeypatch,{2:True,5:True})
    c.auto_charge.config=replace(c.auto_charge.config,enabled=auto_enabled,charger_ip='192.0.2.41',high_soc=80.)
    charger=Charger(manual=True,current=2)
    monkeypatch.setattr(app,'send_charger_control',charger.send)
    monkeypatch.setattr(app,'read_charger_app_status',charger.read)
    c.status_service.apply(1050,dict(alarm(),errors=[])) # Healthy completed docking, before this new incident.
    c._dock_charge_status=dict(state='success',dock_mode='marker_reapproach',action_id='completed',started_at=10.)
    c._dock_charge_in_progress=False;c._mode6_return_verified_action=''
    c._dock_charge_camera_aligned=True;c.auto_charge._dock_charge_verified=True
    c._charging=True;c._battery=50.
    hold.arm_session(c,'completed',(c.motor_recovery.fault_serial,c.motor_recovery.operator_stop_serial))
    hold.note_do2_on(c);hold.note_start(c)
    assert not hold.pending(c) # No fault yet: normal completed charging policy still applies.
    c.status_service.apply(1050,w.alarms);c.status_service.apply(1012,w.safety)
    request=w.request
    async def wire(api,body,**kw):
        result=await request(api,body,**kw)
        if drop_charger and int(api)==6004 and body.get('status') is True:
            charger.current=0;c._charging=False
        return result
    w.request=wire
    # The charging supervisor may run between the alarm and recovery startup.
    await c.auto_charge.tick()
    assert actual=={2:True,5:True} and charger.calls==[]
    c.motor_recovery.observe();await asyncio.wait_for(c.motor_recovery.task,5.)
    await c.auto_charge.tick()
    assert c._motor_recovery_status['state']=='RECOVERED'
    assert actual=={2:True,5:True}
    assert charger.calls==['start_charge']  # DO2 was physically reasserted, so START must be fresh.
    assert charger.current==2 and c._dock_charge_status['state']=='success'
    assert not any(api in {2010,3051,3002,6201,4151} for api,_ in w.sent)


def test_new_run_clears_stale_retained_stop_routing(monkeypatch):
    from seer_client.webui import _controller_mode3_dock_active
    c,w,actual,charger=recovery_case(monkeypatch,'marker_charge_creep')
    assert _controller_mode3_dock_active(dict(dock_charge=c._dock_charge_status,motor_fault_recovery=c._motor_recovery_status))
    c._dock_charge_status=dict(state='success',dock_mode='marker_charge_creep',action_id='new',started_at=2.)
    hold.arm_session(c,'new',(c.motor_recovery.fault_serial,c.motor_recovery.operator_stop_serial))
    assert not _controller_mode3_dock_active(dict(dock_charge=c._dock_charge_status,motor_fault_recovery=c._motor_recovery_status))


def test_motion_after_success_ends_power_retention(monkeypatch):
    c,w,actual,charger=recovery_case(monkeypatch,'marker_reapproach')
    c._dock_charge_status['state']='success';c._vx=c.position_from_native(.02)
    assert not hold.pending(c)
