"""SOC cannot interrupt a dock; completed charge and motor restart share High policy."""
import asyncio
import time
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import AsyncMock
import pytest
from test_cp_auto_charge_policy import setup,Charger
from test_sql_live_row_v40 import case
from test_auto_sql_dock_sync_v41 import auto_state,DONE
from seer_client.dock_charge_policy import begin,finish,attempt_active,maintaining,high_due
from seer_client.dock_coordination import run,snapshot
from seer_client.high_soc_watch import guard_start,restart_blocked


def sample(monkeypatch,soc=36.,enabled=True):
    c,s,pile=setup(monkeypatch,enabled=enabled)
    s.config=replace(s.config,charge_cp='LM1',dock_charge_landmark='LM6',low_soc=30.,high_soc=91.)
    c._battery=soc;c._battery_known=True;c._battery_last_accepted_at=time.monotonic()
    c._station=c._vda_node='LM6';c._map_nodes.update(LM6=(3.,2.,0.),LM1=(1.,2.,0.))
    c._x=3.;c._y=2.;c._vx=c._vy=c._w=c._speed=0.
    s.start=lambda:None
    return c,s,pile


@pytest.mark.asyncio
@pytest.mark.parametrize('enabled',[True,False])
@pytest.mark.parametrize('soc',[20.,36.,90.,91.,96.])
@pytest.mark.parametrize('mode',['classic','marker','marker_charge_creep','marker_pin_insert','marker_two_stage','marker_reapproach','marker_heading_align'])
async def test_every_camera_mode_defers_soc_until_charging_confirmed(monkeypatch,soc,enabled,mode):
    c,s,pile=sample(monkeypatch,soc,enabled);s._high_soc_stop_latched=True
    events=[];send=pile.send
    def wire(ip,action,**kw):events.append(action);return send(ip,action,**kw)
    monkeypatch.setattr('seer_client.webui.send_charger_control',wire)
    monkeypatch.setattr('seer_client.charger_app_manual.send_charger_control',wire)
    async def operation():
        assert attempt_active(c) and not restart_blocked(c)
        s.begin_camera_dock_session();guard_start(c)
        await c.io.set_do(2,True);s._charge_do_state=True
        pile.manual=True;wire('fake','start_charge')
        c._charging=True
        # First charging arrives before the endpoint; it cannot authorize SOC STOP.
        await s.tick();assert pile.calls==['start_charge']
        assert attempt_active(c) and not high_due(c)
        s.confirm_camera_charge();s._manual_dock_charge_signal_armed=True
        await s._update_docked_signal(at_cp=False,task_status=4,charging=True)
        events.append('dock-complete-charging-confirmed')
        return DONE
    result=await run(c,source='CAMERA_SQL',mode=mode,action_id='dock',operation=operation)
    assert result==DONE and snapshot(c)['state']=='SUCCESS' and not attempt_active(c)
    assert s._actual_do_state(5) is True
    if enabled and soc>=91.:
        assert events.index('stop_charge')>events.index('dock-complete-charging-confirmed')
        assert pile.current==0 and s._actual_do_state(2) is False and s._high_soc_stop_latched
    else:
        assert pile.calls==['start_charge'] and pile.current==2 and s._actual_do_state(2) is True
        assert maintaining(c) and not s._high_soc_stop_latched


@pytest.mark.asyncio
@pytest.mark.parametrize('soc',[36.,91.,96.])
@pytest.mark.parametrize('enabled',[True,False])
async def test_actual_sql_action_ignores_old_high_latch_and_completes(monkeypatch,soc,enabled):
    from test_sql_dock_landmark_v9 import adapter_for,action_for,sql_payload
    c,s,pile=sample(monkeypatch,soc,enabled);c.control=object();s._high_soc_stop_latched=True
    calls=[]
    async def physical(vehicle,**kw):
        calls.append(kw);s.begin_camera_dock_session();guard_start(c)
        await c.io.set_do(2,True);s._charge_do_state=True
        pile.manual=True;pile.send('fake','start_charge');c._charging=True
        await s.tick();assert 'stop_charge' not in pile.calls
        s.confirm_camera_charge();return DONE
    monkeypatch.setattr('seer_client.dock_charge.run_dock_charge',physical)
    adapter=adapter_for(c)
    result=await adapter._action_registry.execute(action_for(sql_payload()),adapter)
    assert result.status.value=='FINISHED',result.description
    assert len(calls)==1 and result.description==DONE
    assert pile.current==(0 if enabled and soc>=91. else 2)
    # A High stop after completion does not turn the successful SQL Dock into failure.
    b,cfg,state,row,cur=case(__import__('pathlib').Path('.'),lambda key:(True,'ok','dock-action'))
    row.update(amr_move=True,amr_targetP='Dock')
    b._handle_command(cur,cfg,state,row)
    state['instant_action_states']=[dict(actionId='dock-action',actionStatus='FINISHED',actionResult=result.description)]
    b._handle_command(cur,cfg,state,row)
    assert row['amr_move_complete'] is True


@pytest.mark.asyncio
async def test_auto_start_remains_low_only_but_accepted_dock_survives_soc_rise(monkeypatch):
    c,s,pile=sample(monkeypatch,36.)
    runner=AsyncMock(return_value=DONE);monkeypatch.setattr('seer_client.dock_charge.run_dock_charge',runner)
    await s.tick();assert s._dock_charge_task is None and runner.await_count==0
    c._battery=20.
    async def ready():c._battery=96.
    s._ensure_charger_automatic=ready
    async def physical(*a,**kw):
        guard_start(c);assert attempt_active(c)
        c._charging=True;await c.io.set_do(2,True);s._charge_do_state=True
        pile.manual=True;pile.current=2;s.confirm_camera_charge();return DONE
    monkeypatch.setattr('seer_client.dock_charge.run_dock_charge',physical)
    await s.tick();await s._dock_charge_task
    assert pile.current==0 and s._high_soc_stop_latched and not s._dock_charge_verified


@pytest.mark.asyncio
async def test_auto_off_completed_sql_dock_keeps_charge_above_high(monkeypatch):
    c,s,pile=sample(monkeypatch,36.,False)
    item,_=begin(c,source='CAMERA_SQL')
    await c.io.set_do(2,True);s._charge_do_state=True
    pile.manual=True;pile.current=2;c._charging=True;s.confirm_camera_charge()
    await finish(c,item,DONE)
    await s.tick();assert pile.current==2 and maintaining(c)
    c._battery=91.;await s.tick()
    assert pile.current==2 and s._actual_do_state(2) is True and maintaining(c)
    assert not pile.calls


@pytest.mark.asyncio
@pytest.mark.parametrize('soc',[36.,91.,96.])
async def test_motor_recovery_reads_current_soc_before_restoring_outputs(monkeypatch,soc):
    from test_motor_pulse_release_v37 import coupled
    c,w,actual,pile=coupled(monkeypatch)
    c.auto_charge.config=replace(c.auto_charge.config,enabled=True,high_soc=91.)
    c._battery=36.;c._battery_known=True;c._battery_last_accepted_at=time.monotonic()
    w.battery_payload=dict(ret_code=0,battery_level=soc/100.,charging=False)
    request=w.request
    async def drop(api,body,**kw):
        response=await request(api,body,**kw)
        if int(api)==6004 and body['status']:actual[2]=False;pile.current=0;c._charging=False
        return response
    w.request=drop
    c.motor_recovery.observe();await c.motor_recovery.task
    assert c._motor_recovery_status['state']=='RECOVERED',c._motor_recovery_status
    assert actual[5] is True
    if soc>=91.:
        assert actual[2] is False and 'start_charge' not in pile.calls
        assert c.auto_charge._high_soc_stop_latched
        assert not any(api==6001 and body.get('id')==2 and body.get('status') is True for api,body in w.sent)
    else:assert actual[2] is True and pile.calls==['start_charge'] and pile.current==2


@pytest.mark.asyncio
async def test_motor_restore_waits_for_missing_soc_without_marking_motor_failure(monkeypatch):
    from test_motor_pulse_release_v37 import coupled
    c,w,actual,pile=coupled(monkeypatch,existing=True)
    c.auto_charge.config=replace(c.auto_charge.config,enabled=True)
    w.battery_payload=dict(ret_code=0,charging=False)
    actual[2]=False;pile.current=0
    c.motor_recovery.observe();await c.motor_recovery.task
    assert c._motor_recovery_status['state']=='RECOVERED'
    assert actual[2] is False and 'start_charge' not in pile.calls


def test_sql_new_location_does_not_inherit_old_dock_completion(tmp_path):
    sent=[];b,cfg,state,row,cur=case(tmp_path,lambda key:(True,'ok','dock-1'))
    b._command_sender=lambda key,target:(sent.append(target) or True,'ok','move-1')
    row.update(amr_move=True,amr_targetP='Dock');b._handle_command(cur,cfg,state,row)
    row['amr_targetP']='LM5'
    b._handle_command(cur,cfg,state,row);assert sent==[]
    state['instant_action_states']=[dict(actionId='dock-1',actionStatus='FINISHED',actionResult=DONE)]
    b._handle_command(cur,cfg,state,row)
    assert not row['amr_move_complete'] and b._active is None
    b._handle_command(cur,cfg,state,row)
    assert sent==['LM5'] and not row['amr_move_complete']


def test_sql_location_during_auto_waits_for_post_completion_soc(tmp_path):
    sent=[];b,cfg,state,row,cur=case(tmp_path,lambda key:pytest.fail('duplicate dock'))
    b._command_sender=lambda key,target:(sent.append(target) or True,'ok','move-1')
    auto_state(state);b._handle_command(cur,cfg,state,row)
    row.update(amr_move=True,amr_targetP='LM5')
    for phase in ['RUNNING','POST_DOCK_SOC']:
        auto_state(state,phase);b._handle_command(cur,cfg,state,row)
        assert not sent and not row['amr_move_complete']
    auto_state(state,'SUCCESS');b._handle_command(cur,cfg,state,row)
    assert sent==['LM5'] and not row['amr_move_complete']


@pytest.mark.asyncio
@pytest.mark.parametrize('soc',[36.,91.,96.])
@pytest.mark.parametrize('enabled',[True,False])
async def test_actual_mode3_contact_and_seating_finish_before_soc_stop(monkeypatch,soc,enabled):
    from test_mode3_manual_charge_v10 import context,run as physical_dock
    c,s,pile=context(monkeypatch,manual=True)
    s.config=replace(s.config,enabled=enabled,high_soc=91.)
    c._battery=soc;c._battery_known=True;c._battery_last_accepted_at=time.monotonic()
    s._high_soc_stop_latched=True
    move=c.move_straight_imu_mm
    async def interleave(mm,speed,**kw):
        result=await move(mm,speed,**kw)
        assert attempt_active(c)
        await s.tick()
        assert 'stop_charge' not in pile.calls
        return result
    c.move_straight_imu_mm=interleave
    result=await physical_dock(c)
    assert result.startswith('dock_charge 완료:') and len(c.steps)==7
    assert c._dock_charge_status['state']=='success'
    assert pile.current==(0 if enabled and soc>=91. else 2)
    if enabled and soc>=91.:
        c._charging=False;await s.tick();await s.tick()
        assert s._actual_do_state(5) is True and s._actual_do_state(2) is False


@pytest.mark.asyncio
@pytest.mark.parametrize('when',['do2_queue','start_before_send','start_after_send'])
async def test_high_soc_arriving_during_motor_restore_wins_before_late_start(monkeypatch,when):
    import seer_client.charger_app_manual as app
    from test_motor_pulse_release_v37 import coupled
    c,w,actual,pile=coupled(monkeypatch)
    c.auto_charge.config=replace(c.auto_charge.config,enabled=True,high_soc=91.)
    c._battery=36.;c._battery_known=True;c._battery_last_accepted_at=time.monotonic()
    request=w.request
    def high():c._battery=91.;c._battery_last_accepted_at=time.monotonic()
    async def wire(api,body,**kw):
        if when=='do2_queue' and int(api)==6001 and body.get('id')==2 and body.get('status') is True:high()
        result=await request(api,body,**kw)
        if int(api)==6004 and body['status']:actual[2]=False;pile.current=0;c._charging=False
        return result
    w.request=wire
    send=pile.send;sent=[]
    def charger(ip,action,**kw):
        if action=='start_charge' and when=='start_before_send':
            high();kw['before_send']()
        result=send(ip,action,**kw);sent.append(action)
        if action=='start_charge' and when=='start_after_send':high()
        return result
    monkeypatch.setattr(app,'send_charger_control',charger)
    c.motor_recovery.observe();await c.motor_recovery.task
    assert c._motor_recovery_status['state']=='RECOVERED'
    assert actual[2] is False and actual[5] is True and pile.current==0
    assert c.auto_charge._high_soc_stop_latched
    if when!='start_after_send':assert 'start_charge' not in sent
    else:assert sent[-1]=='stop_charge'


@pytest.mark.asyncio
@pytest.mark.parametrize('soc',[36.,91.])
async def test_already_charging_at_cp_acknowledges_real_charge_without_second_motion(monkeypatch,soc):
    from test_sql_dock_landmark_v9 import adapter_for,action_for,sql_payload
    c,s,pile=sample(monkeypatch,soc,False)
    c._vda_node='LM1';c._x=1.;c._charging=True;c.control=object()
    await c.io.set_do(2,True);s._charge_do_state=True
    pile.manual=True;pile.current=2;s._high_soc_stop_latched=True
    forbidden=AsyncMock(side_effect=AssertionError('already physically charged at CP'))
    monkeypatch.setattr('seer_client.dock_charge.run_dock_charge',forbidden)
    result=await adapter_for(c)._action_registry.execute(action_for(sql_payload()),adapter_for(c))
    assert result.status.value=='FINISHED' and result.description.startswith('cp_charge 완료:')
    assert not c.navigation.calls and forbidden.await_count==0
    assert pile.current==2  # Auto OFF: real CP charging is independent of SOC.


@pytest.mark.asyncio
async def test_operator_stop_and_departure_remain_above_docking_soc_defer(monkeypatch):
    from seer_client.dock_charge_policy import motor_decision,guard_motor_start
    c,s,pile=sample(monkeypatch,96.)
    token,_=begin(c,source='CAMERA_SQL')
    assert motor_decision(c)=='DOCKING'
    s._operator_charge_stop=True
    assert motor_decision(c)=='STOP_END'
    with pytest.raises(RuntimeError,match='STOP_END'):guard_motor_start(c)
    await finish(c,token,error=RuntimeError('operator stop'))


@pytest.mark.asyncio
@pytest.mark.parametrize('mode',['classic','marker'])
@pytest.mark.parametrize('charging',[False,True])
async def test_standalone_live_camera_defers_soc_and_preserves_alignment_algorithm(monkeypatch,mode,charging):
    from test_sql_dock_landmark_v9 import adapter_for,action_for
    c,s,pile=sample(monkeypatch,96.,False);c.control=object()
    s._high_soc_stop_latched=True
    async def camera(vehicle,**kwargs):
        assert kwargs['dock_mode']==mode and attempt_active(c)
        c._charging=charging
        await s.tick();assert pile.calls==[]
        return SimpleNamespace(success=True,phase='DOCKED',message='camera aligned')
    monkeypatch.setattr('seer_client.docking_action.run_camera_docking',camera)
    payload=dict(actionId='alignment',actionType='seerCameraDock',actionParameters=[dict(key='dock_mode',value=mode)])
    adapter=adapter_for(c)
    result=await adapter._action_registry.execute(action_for(payload),adapter)
    assert result.status.value=='FINISHED' and not attempt_active(c)
    assert 'stop_charge' not in pile.calls  # Auto OFF cannot stop at High SOC.
    assert not c.navigation.calls


@pytest.mark.asyncio
async def test_preview_does_not_replace_high_soc_end_latch(monkeypatch):
    from seer_client.dock_charge_policy import alignment_operation
    c,s,pile=sample(monkeypatch,96.,False);s._high_soc_stop_latched=True
    runner=AsyncMock(return_value=SimpleNamespace(success=True))
    await alignment_operation(c,runner,live=False)
    assert s._high_soc_stop_latched and not attempt_active(c) and not pile.calls


@pytest.mark.asyncio
@pytest.mark.parametrize('enabled',[False,True])
async def test_later_high_soc_follows_auto_checkbox_after_motor_restore_retirement(monkeypatch,enabled):
    from test_motor_pulse_release_v37 import coupled
    from seer_client.motor_charge_watch import tick
    c,w,actual,pile=coupled(monkeypatch)
    monkeypatch.setattr('seer_client.webui.send_charger_control',pile.send)
    monkeypatch.setattr('seer_client.webui.read_charger_app_status',pile.read)
    s=c.auto_charge;s.config=replace(s.config,enabled=enabled,high_soc=91.)
    # This completed session now has a real motor fault and runs the full recovery.
    c._dock_soc_policy=dict(active=False,completed=True,maintain=True)
    c._charging=True;s._dock_charge_verified=True
    c.motor_recovery.observe();await c.motor_recovery.task
    assert c._motor_recovery_status['state']=='RECOVERED'
    hold=c._dock_motor_charger_hold;r=c.motor_recovery
    await tick(r)
    hold['post_restore_good_since']=time.monotonic()-5.01
    hold['post_restore_last_verified']=time.monotonic();r._charge_watch_at=-float('inf')
    await tick(r)
    assert hold['restoration_completed'] and not hold['retained']
    assert pile.current==2 and actual[2] is True
    c._battery=91.;c._battery_last_accepted_at=time.monotonic()
    await s.tick()
    assert pile.current==(0 if enabled else 2) and actual[2] is (not enabled) and actual[5] is True,dict(
        high_status=getattr(s,'_high_soc_stop_status',{}),battery=c._battery,
        sample=getattr(c,'_motor_restore_soc_sample',{}),dock_in_progress=getattr(c,'_dock_charge_in_progress',False),
        calls=pile.calls,reason=s.decision_reason,outputs=actual)
    starts=pile.calls.count('start_charge')
    for _ in range(3):
        r._charge_watch_at=-float('inf');await tick(r);await s.tick()
    assert pile.calls.count('start_charge')==starts and actual[2] is (not enabled)


@pytest.mark.asyncio
async def test_high_watch_cannot_cancel_already_completed_auto_dock_during_soc_read(monkeypatch):
    c,s,pile=sample(monkeypatch,96.)
    entered=asyncio.Event();release=asyncio.Event()
    async def battery():
        entered.set();await release.wait()
        return dict(ret_code=0,battery_level=.96,charging=True)
    c.status_service=SimpleNamespace(get_battery=battery)
    async def physical():
        s.begin_camera_dock_session();s.confirm_camera_charge()
        await c.io.set_do(2,True);s._charge_do_state=True
        c._charging=True;pile.manual=True;pile.current=2
        return DONE
    owner=asyncio.create_task(run(c,source='AUTO_CHARGE',mode='marker_charge_creep',action_id='auto',operation=physical))
    s._dock_charge_task=owner
    try:
        await asyncio.wait_for(entered.wait(),1.)
        assert snapshot(c)['state']=='POST_DOCK_SOC'
        await s.tick()
        assert not owner.cancelled() and not owner.cancelling()
        assert pile.current==0 and s._actual_do_state(2) is False
        release.set();assert await owner==DONE
        assert snapshot(c)['state']=='SUCCESS'
    finally:
        release.set()
        if not owner.done():owner.cancel()
        await asyncio.gather(owner,return_exceptions=True)
