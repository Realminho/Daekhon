"""Real policy/IPC handlers against fake charger, IO and SQL; no hardware."""
import asyncio
import json
import os
import subprocess
import sys
import threading
import time
from dataclasses import replace
from pathlib import Path
from unittest.mock import AsyncMock
import pytest
from test_low_soc_sql_v44 import build,DONE
from test_sql_live_row_v40 import case
from test_auto_sql_dock_sync_v41 import auto_state
from test_post_charge_dz_ui_v14 import ui


@pytest.mark.asyncio
async def test_cancelled_cp_start_drains_wire_and_stops_before_releasing_transaction(monkeypatch):
    from seer_client.webui import _SEER_CHARGER_TX_LOCK
    from seer_client.mode3_charger import stop_manual_contact_charger
    import seer_client.charger_app_manual as app
    c,s,charger=build(monkeypatch,'LM1');entered=threading.Event();release=threading.Event();finished=threading.Event()
    send=charger.send
    def wire(ip,action,**kw):
        if action=='start_charge':
            entered.set()
            assert release.wait(3.),'offline START barrier'
            result=send(ip,action,**kw);finished.set();return result
        return send(ip,action,**kw)
    monkeypatch.setattr(app,'send_charger_control',wire)
    task=asyncio.create_task(s.tick());s._task=task
    try:
        assert await asyncio.to_thread(entered.wait,2.)
        stop=asyncio.create_task(s.stop());await asyncio.sleep(.02)
        assert _SEER_CHARGER_TX_LOCK.locked() and not stop.done() and not finished.is_set()
        with pytest.raises(RuntimeError,match='BUSY'):await stop_manual_contact_charger(c)
    finally:release.set()
    await stop
    assert charger.calls[-2:]==['start_charge','stop_charge']
    assert charger.current==0 and s._actual_do_state(2) is False and not _SEER_CHARGER_TX_LOCK.locked()


def test_os_transaction_lock_serializes_independent_processes_and_recovers_on_exit(tmp_path):
    from seer_client.charger_transaction import ChargerTransactionLock
    source=Path(__file__).resolve().parents[1]/'src'
    lock=ChargerTransactionLock(tmp_path/'charger.lock')
    script="""import sys
sys.path.insert(0,sys.argv[1])
from seer_client.charger_transaction import ChargerTransactionLock
lock=ChargerTransactionLock(sys.argv[2])
print(int(lock.acquire(False)),flush=True)
"""
    def child():
        result=subprocess.run([sys.executable,'-X','utf8','-c',script,str(source),str(lock.path)],
            capture_output=True,text=True,timeout=10.)
        assert result.returncode==0,result.stderr
        return int(result.stdout.strip())
    assert lock.acquire(False)
    try:assert child()==0
    finally:lock.release()
    assert child()==1
    # Child exits without calling release; the OS releases its lock.
    assert lock.acquire(False);lock.release()


@pytest.mark.asyncio
async def test_legacy_auto_restore_waits_for_transaction_and_retries(monkeypatch):
    from seer_client.webui import _SEER_CHARGER_TX_LOCK
    c,s,charger=build(monkeypatch,'LM1')
    s.config=replace(s.config,charger_auto_restore_enabled=True)
    c._charging=False;c._charging_status_seq=5;c._charging_status_at=time.monotonic()
    s._charger_restore_armed=True;s._charger_restore_off_samples=2
    await c.io.set_do(2,False)
    assert _SEER_CHARGER_TX_LOCK.acquire(False)
    try:
        await s._tick_charger_auto_restore()
        assert not charger.calls and not s._charger_restore_sent and s._charger_restore_armed
    finally:_SEER_CHARGER_TX_LOCK.release()
    c._charging_status_seq+=1
    await s._tick_charger_auto_restore()
    assert charger.calls==['automatic_mode'] and s._charger_restore_sent


@pytest.mark.asyncio
async def test_direct_cp_high_stop_keeps_do5_at_actual_insertion_pose(monkeypatch):
    c,s,charger=build(monkeypatch,'LM1');c._x=1.025
    await s.tick();c._charging=True;await s.tick()
    assert s._actual_do_state(5) is True
    c._battery=88.;await s.tick();c._charging=False
    await s.tick();await s.tick()
    assert s._actual_do_state(5) is True and charger.current==0
    c._x+=.1
    # The monitor still drops DO5 after actual measured departure.
    await s._update_docked_signal(at_cp=False,task_status=4,charging=False)
    await s._update_docked_signal(at_cp=False,task_status=4,charging=False)
    assert s._actual_do_state(5) is False


def test_sql_replaces_old_auto_watch_after_adapter_restart(tmp_path):
    sent=[];b,cfg,s,row,cur=case(tmp_path,lambda key:(sent.append(1) or True,'ok','new-dock'))
    auto_state(s,session='old');b._handle_command(cur,cfg,s,row)
    auto_state(s,session='new');b._handle_command(cur,cfg,s,row)
    assert b._auto_dock_watch['session']=='new' and not row['amr_move_complete']
    auto_state(s,'SUCCESS',session='new');b._handle_command(cur,cfg,s,row)
    assert row['amr_move_complete'] and b._auto_dock_seen=='new' and not sent
    assert any(e['event']=='AUTO_DOCK_SESSION_REPLACED' for e in b.recent_events())


def test_missing_auto_feedback_never_fabricates_success_and_explicit_reset_frees_old_watch(tmp_path):
    sent=[];b,cfg,s,row,cur=case(tmp_path,lambda key:(sent.append(1) or True,'ok','new-dock'))
    auto_state(s,session='old');b._handle_command(cur,cfg,s,row)
    s['dock_coordination']={}
    row.update(amr_move=False,amr_moving=False,amr_targetP='',amr_move_complete=False)
    b._handle_command(cur,cfg,s,row)
    assert not b._auto_dock_watch and not row['amr_move_complete']
    row.update(amr_move=True,amr_targetP='Dock');b._handle_command(cur,cfg,s,row)
    assert sent==[1]


@pytest.mark.parametrize('target',['LM6','LM5','STAGING_OTHER'])
def test_leftover_sql_move_does_not_cancel_or_redispatch_automatic_dock(tmp_path,target):
    sent=[];b,cfg,s,row,cur=case(tmp_path,lambda key:pytest.fail('duplicate dock'))
    b._command_sender=lambda key,target:(sent.append(target) or True,'ok','new-order')
    row.update(amr_move=True,amr_targetP=target,amr_move_complete=True)
    auto_state(s,session='low-dock')
    b._handle_command(cur,cfg,s,row)
    assert row['amr_moving'] and not row['amr_move_complete'] and not sent
    b._handle_command(cur,cfg,s,row);assert not sent
    auto_state(s,'SUCCESS',session='low-dock');b._handle_command(cur,cfg,s,row)
    assert row['amr_move_complete']
    for _ in range(3):b._handle_command(cur,cfg,s,row)
    assert row['amr_move_complete'] and not sent and row['amr_targetP']==target
    row.update(amr_move=True,amr_targetP='LM_NEW')
    b._handle_command(cur,cfg,s,row)
    assert sent==['LM_NEW']


@pytest.mark.asyncio
@pytest.mark.parametrize('charging_signal',[True,False])
@pytest.mark.parametrize('start_source',['auto','manual'])
async def test_sql_cp_start_joins_and_confirms_actual_charge_without_second_auto_preparation(monkeypatch,charging_signal,start_source):
    import seer_client.charger_app_manual as app
    from seer_client.dock_coordination import active,snapshot
    from test_sql_dock_landmark_v9 import adapter_for,action_for,sql_payload
    c,s,charger=build(monkeypatch,'LM1');s.start=lambda:None;c.control=object()
    entered=threading.Event();release=threading.Event();send=charger.send
    def wire(ip,action,**kw):
        if action=='start_charge':entered.set();assert release.wait(3.)
        result=send(ip,action,**kw)
        if action=='start_charge' and charging_signal:
            from seer_client.status import SeerStatusService
            SeerStatusService(c)._apply_battery({'charging':True})
        return result
    monkeypatch.setattr(app,'send_charger_control',wire)
    if start_source=='manual':
        from seer_client.operator_charge_start import start
        await c.io.set_do(2,False)
        operation=start(c)
    else:operation=s.tick()
    task=asyncio.create_task(operation)
    assert await asyncio.to_thread(entered.wait,2.)
    assert active(c) and snapshot(c)['kind']=='CP_CHARGE'
    adapter=adapter_for(c)
    sql=asyncio.create_task(adapter._action_registry.execute(action_for(sql_payload()),adapter))
    try:
        await asyncio.sleep(.03)
        assert not sql.done() and charger.calls.count('automatic_mode')==0
    finally:release.set()
    await task;result=await sql
    if charging_signal:
        assert result.status.value=='FINISHED' and result.description.startswith('cp_charge 완료:')
    else:
        assert result.status.value=='FAILED' and 'cp_charge 완료:' not in result.description
    assert charger.calls.count('start_charge')==1 and not c.navigation.calls


@pytest.mark.asyncio
@pytest.mark.parametrize('ending',['high','departure','stop','stale_soc'])
async def test_verified_charge_repair_never_overrides_normal_termination(monkeypatch,ending):
    c,s,charger=build(monkeypatch,'LM1');s._dock_charge_verified=s._auto_cycle_active=True
    c._charging=False;await c.io.set_do(2,False);s._charge_do_state=True
    if ending=='high':c._battery=88.
    elif ending=='departure':s._external_departure_override=True
    elif ending=='stop':c._mode3_output_stop_requested=True
    else:c._battery_last_accepted_at=time.monotonic()-100.
    await s.tick()
    assert 'start_charge' not in charger.calls and s._actual_do_state(2) is not True


@pytest.mark.asyncio
async def test_do2_drop_at_cp_restarts_charger_without_old_30_second_delay(monkeypatch):
    c,s,charger=build(monkeypatch,'LM1');await s.tick()
    assert s._cp_charge_started and charger.calls.count('start_charge')==1
    c._charging=False;charger.current=0
    for item in c.io.cache.latest['DO']:
        if item['id']==2:item['status']=False
    await s.tick()
    assert charger.calls.count('start_charge')==2 and s._actual_do_state(2) is True


@pytest.mark.asyncio
async def test_motor_restore_finishes_after_five_seconds_and_never_restarts_same_incident(monkeypatch):
    from test_motor_pulse_release_v37 import coupled
    from seer_client.motor_charge_watch import tick
    c,w,actual,charger=coupled(monkeypatch);c._charging=True
    c.motor_recovery.observe();await c.motor_recovery.task
    hold=c._dock_motor_charger_hold;r=c.motor_recovery
    # Advance the five-second observation window without sleeping or changing
    # production constants. Refresh real fake IO/BMS/charger every sample.
    c._charging_status_at=time.monotonic()
    await tick(r)
    assert hold.get('post_restore_good_since') is not None
    hold['post_restore_good_since']=time.monotonic()-5.01
    hold['post_restore_last_verified']=time.monotonic()
    r._charge_watch_at=-float('inf');c._charging_status_at=time.monotonic()
    await tick(r)
    assert hold['restoration_completed'] and not hold['retained']
    assert c._motor_recovery_status['charge_maintenance']['state']=='COMPLETE'
    count=len(charger.calls);before=len(w.sent)
    actual[2]=False;charger.current=0;c._charging=False
    for _ in range(3):r._charge_watch_at=-float('inf');await tick(r)
    assert len(charger.calls)==count and len(w.sent)==before and actual[2] is False


@pytest.mark.asyncio
async def test_motor_confirmation_requires_fresh_continuous_charge(monkeypatch):
    from test_motor_pulse_release_v37 import coupled
    from seer_client.motor_charge_watch import tick
    c,w,actual,charger=coupled(monkeypatch);c._charging=True
    c.motor_recovery.observe();await c.motor_recovery.task
    hold=c._dock_motor_charger_hold;r=c.motor_recovery
    hold['post_restore_good_since']=time.monotonic()-10.
    c._charging_status_at=time.monotonic()-20.
    w.battery_payload=dict(ret_code=0,battery_level=.65) # SOC refresh cannot refresh omitted charging feedback.
    await tick(r)
    assert not hold.get('restoration_completed') and hold['post_restore_good_since'] is None


@pytest.mark.asyncio
async def test_operator_charger_stop_wins_and_keeps_completed_do5(monkeypatch):
    from seer_client.operator_charge_stop import stop
    c,s,charger=build(monkeypatch,'LM1')
    await s.tick();c._charging=True;await s.tick()
    assert s._actual_do_state(5) is True
    await stop(c);c._charging=False
    c._battery = s.config.low_soc + 0.5  # above Low: explicit STOP still holds
    count=len(charger.calls)
    for _ in range(4):await s.tick()
    assert len(charger.calls)==count and charger.current==0 and s._actual_do_state(2) is False
    assert s._actual_do_state(5) is True and s._operator_charge_stop


@pytest.mark.asyncio
async def test_cancel_high_or_stop_during_live_do2_repair_cannot_reassert_on(monkeypatch):
    import seer_client.charger_app_manual as app
    c,s,charger=build(monkeypatch,'LM1');s._dock_charge_verified=s._auto_cycle_active=True
    s._camera_completed_pose_native=s._dock_reference_pose_native=(c._x,c._y,c._th)
    await c.io.set_do(2,True);s._charge_do_state=True;c._charging=False
    send=charger.send
    def wire(ip,action,**kw):
        result=send(ip,action,**kw)
        if action=='start_charge':s._operator_charge_stop=True
        return result
    monkeypatch.setattr(app,'send_charger_control',wire)
    await s.tick()
    assert charger.current==0 and charger.calls[-1]=='stop_charge'


def test_completed_auto_charge_manual_stop_uses_adapter_intent_before_physical_stop(monkeypatch,ui):
    import seer_client.webui as webui
    from test_mode3_manual_stop_v17 import controller_state,post_stop
    _,web=ui
    controller_state(monkeypatch,web,dict(auto_charge_cycle_active=True,
        dock_charge=dict(state='success',dock_mode='marker_charge_creep')))
    calls=[]
    monkeypatch.setattr(webui,'_charger_stop_via_adapter',lambda w,key:(calls.append(key) or True,'queued','charge-stop'))
    monkeypatch.setattr(webui,'_charger_execute_sequence',lambda *a:pytest.fail('STOP bypassed Adapter intent'))
    status,result=post_stop(web)
    assert status==202 and result['pending'] and not result['command_sent'] and calls==['seer:R1']


@pytest.mark.asyncio
async def test_actual_stop_action_handler_is_registered_and_latches_auto_restart(monkeypatch):
    from test_sql_dock_landmark_v9 import adapter_for,action_for
    c,s,charger=build(monkeypatch,'LM1');s.start=lambda:None
    await s.tick();adapter=adapter_for(c)
    result=await adapter._action_registry.execute(action_for({'actionId':'stop-charge-test',
        'actionType':'seerStopCharging','blockingType':'NONE','actionParameters':[]}),adapter)
    assert result.status.value=='FINISHED' and s._operator_charge_stop
    assert charger.current==0 and s._actual_do_state(2) is False


@pytest.mark.asyncio
async def test_direct_cp_does_not_start_if_soc_recovers_during_preflight(monkeypatch):
    c,s,charger=build(monkeypatch,'LM1')
    def read_status(*args, **kwargs):
        c._battery = 87.
        return charger.read(*args, **kwargs)
    monkeypatch.setattr('seer_client.charger_app_manual.read_charger_app_status',read_status)
    await s.tick()
    assert 'start_charge' not in charger.calls and not s._cp_charge_started and not c.navigation.calls
    assert '준비 중 SOC가 Low 기준을 넘어' in s.decision_reason


def test_new_adapter_with_no_dock_session_drops_old_watch_and_accepts_current_sql_dock(tmp_path):
    sent=[];b,cfg,s,row,cur=case(tmp_path,lambda key:(sent.append(1) or True,'ok','new-dock'))
    s['controller_instance_id']='adapter-A';auto_state(s,session='before-restart')
    b._handle_command(cur,cfg,s,row)
    s.update(controller_instance_id='adapter-B',dock_coordination={})
    row.update(amr_move=True,amr_targetP='Dock')
    b._handle_command(cur,cfg,s,row)
    assert sent==[1] and not b._auto_dock_watch and not row['amr_move_complete']


@pytest.mark.asyncio
async def test_direct_cp_motor_intent_uses_same_restore_and_five_second_retirement(monkeypatch):
    from test_motor_pulse_release_v37 import coupled
    from seer_client.dock_motor_charger_hold import arm_direct_cp,note_do2_on,note_start,_current
    from seer_client.motor_charge_watch import tick
    c,w,actual,charger=coupled(monkeypatch)
    previous=c._dock_charge_status.copy()
    arm_direct_cp(c);note_do2_on(c);note_start(c)
    hold=_current(c)
    assert hold['kind']=='CP_CHARGE' and c._dock_charge_status.get('dock_mode')==previous.get('dock_mode')
    request=w.request
    async def drop(api,body,**kw):
        result=await request(api,body,**kw)
        if int(api)==6004 and body['status']:actual[2]=False;charger.current=0;c._charging=False
        return result
    w.request=drop
    c.motor_recovery.observe();await c.motor_recovery.task
    assert actual[2] is True and charger.calls==['start_charge'] and hold['state']=='VERIFIED'
    c._charging=True;c._charging_status_at=time.monotonic()
    hold.update(post_restore_good_since=time.monotonic()-5.01,post_restore_last_verified=time.monotonic())
    await tick(c.motor_recovery)
    assert hold['restoration_completed'] and not hold['retained']


@pytest.mark.asyncio
async def test_new_motor_incident_can_restore_after_prior_five_second_watch_completed(monkeypatch):
    from test_motor_pulse_release_v37 import coupled
    from test_motor_recovery_v20 import alarm
    from seer_client.motor_charge_watch import tick
    c,w,actual,charger=coupled(monkeypatch);c._charging=True
    c.motor_recovery.observe();await c.motor_recovery.task
    hold=c._dock_motor_charger_hold;r=c.motor_recovery
    c._charging_status_at=time.monotonic()
    hold.update(post_restore_good_since=time.monotonic()-5.01,post_restore_last_verified=time.monotonic())
    await tick(r);assert hold['restoration_completed']
    old_serial=r.fault_serial
    w.alarms=alarm();c.status_service.apply(1050,w.alarms)
    request=w.request
    async def drop(api,body,**kw):
        result=await request(api,body,**kw)
        if int(api)==6004 and body['status']:actual[2]=False;charger.current=0;c._charging=False
        return result
    w.request=drop
    r.observe();await r.task
    assert r.fault_serial>old_serial and actual[2] is True and charger.current==2
    assert not hold.get('restoration_completed') and hold['retained']


def test_new_same_target_after_move_false_is_not_mistaken_for_residual_move(tmp_path):
    sent=[];b,cfg,s,row,cur=case(tmp_path,lambda key:pytest.fail('duplicate dock'))
    b._command_sender=lambda key,target:(sent.append(target) or True,'ok','new-order')
    row.update(amr_move=True,amr_targetP='LM6',amr_move_complete=True)
    s['current_position']='LM5';auto_state(s,session='low-dock')
    b._handle_command(cur,cfg,s,row)
    row.update(amr_move=False,amr_targetP='')
    b._handle_command(cur,cfg,s,row)
    row.update(amr_move=True,amr_targetP='LM6')
    b._handle_command(cur,cfg,s,row)
    assert sent==[] # New request waits until the accepted camera dock has completed.
    auto_state(s,'SUCCESS',session='low-dock')
    b._handle_command(cur,cfg,s,row)
    assert sent==['LM6']


@pytest.mark.asyncio
async def test_operator_stop_ack_without_physical_stop_is_unconfirmed_and_cannot_restart(monkeypatch):
    import seer_client.operator_charge_stop as stopping
    import seer_client.charger_app_manual as app
    c,s,charger=build(monkeypatch,'LM1');await s.tick()
    monkeypatch.setattr(stopping,'VERIFY_S',.06)
    def ack_only(ip,action,**kw):return dict(acknowledged=True)
    monkeypatch.setattr(app,'send_charger_control',ack_only)
    with pytest.raises(RuntimeError,match='USER_CHARGE_STOP_UNCONFIRMED'):await stopping.stop(c)
    count=len(charger.calls)
    for _ in range(2):await s.tick()
    assert s._operator_charge_stop and s._actual_do_state(2) is False and len(charger.calls)==count


@pytest.mark.asyncio
@pytest.mark.parametrize('point',['LM6','LM5'])
async def test_sql_pending_move_to_current_point_finishes_then_allows_low_without_bit_reset(monkeypatch,tmp_path,point):
    c,s,charger=build(monkeypatch,point)
    b,cfg,state,row,cur=case(tmp_path,lambda key:(True,'ok','unused'))
    state['current_position']=point
    row.update(amr_move=True,amr_move_complete=False,amr_targetP=point)
    b._departure_sender=lambda *a:(True,'prepared')
    releases=[];b._release_sender=lambda *a:(releases.append(1) or True,'released')
    await s.prepare_external_departure(reason='Daekhon SQL move')
    b._handle_command(cur,cfg,state,row)
    assert row['amr_move_complete'] is True and row['amr_move'] is True
    assert not releases
    b._flush_release_after_commit(cfg);assert releases==[1]
    from seer_client.sql_move_handoff import release
    await release(c,reason='same target stopped; ACK independent')
    runner=AsyncMock(return_value=DONE);monkeypatch.setattr('seer_client.dock_charge.run_dock_charge',runner)
    await s.tick();await s._dock_charge_task
    assert runner.await_count==1 and runner.call_args.kwargs['landmark']=='LM6'
