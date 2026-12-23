import asyncio
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import AsyncMock
import pytest
from seer_client.sql_move_handoff import release
from test_cp_auto_charge_policy import setup
from test_sql_live_row_v40 import case
from test_auto_sql_dock_sync_v41 import DONE


def stopped_case(monkeypatch):
    c,s,charger=setup(monkeypatch,enabled=False,manual=False)
    c._station=c._vda_node='LM6';c._x=3.;c._y=2.;c._battery=23.
    c._vx=c._vy=c._speed=c._w=0.;c._task_status=4
    c._map_nodes['LM6']=(3.,2.,0.)
    s.config=replace(s.config,dock_charge_landmark='LM6')
    s._external_departure_override=True;s._external_departure_reason='Daekhon SQL move'
    return c,s,charger


@pytest.mark.asyncio
async def test_exact_auto_off_low_soc_lm6_stale_move_hold_is_handed_to_actual_sql_dock(monkeypatch):
    from test_sql_dock_landmark_v9 import adapter_for,action_for,sql_payload
    c,s,charger=stopped_case(monkeypatch);c.control=object();s.start=lambda:None
    before=list(c.io.calls);dock=AsyncMock(return_value=DONE)
    monkeypatch.setattr('seer_client.dock_charge.run_dock_charge',dock)
    adapter=adapter_for(c)
    result=await adapter._action_registry.execute(action_for(sql_payload()),adapter)
    assert result.status.value=='FINISHED',result.description
    assert result.description==DONE and dock.await_count==1 and not s.external_departure_override
    assert s._sql_move_handoff['released'] and not s.config.enabled
    assert c.io.calls==before and charger.calls==[] # Handoff itself has no relay/charger side effects.


def test_all_false_reset_releases_previous_sql_hold_after_commit_even_when_complete_already_false(tmp_path):
    b,cfg,state,row,cur=case(tmp_path,lambda key:(True,'ok','dock'))
    b._command_sender=lambda *args:(True,'ok','prior-order')
    b._departure_sender=lambda *args:(True,'prepared')
    calls=[];b._release_sender=lambda *args:(calls.append(1) or True,'released')
    state['current_position']='LM5';row.update(amr_move=True,amr_targetP='LM6')
    b._handle_command(cur,cfg,state,row)
    state.update(current_position='LM6',order_id='prior-order',target_id='LM6')
    b._handle_command(cur,cfg,state,row);b._handle_command(cur,cfg,state,row)
    assert row['amr_move_complete'] is True and b._sql_move_hold_owned
    row.update(amr_move=False,amr_targetP='',amr_move_complete=False,amr_moving=False)
    b._handle_command(cur,cfg,state,row)
    assert calls==[] and b._release_after_commit_reason # No release before DB commit.
    b._flush_release_after_commit(cfg)
    assert calls==[1] and not b._sql_move_hold_owned


@pytest.mark.parametrize('guard',['active','moving','camera','motor','emergency','offline','dock_complete'])
def test_neutral_row_does_not_release_live_or_completed_charging_job(tmp_path,guard):
    b,cfg,state,row,cur=case(tmp_path,lambda key:(True,'ok','dock'))
    state.update(external_move_hold=True,external_move_hold_reason='Daekhon SQL move')
    if guard=='active':b._active=dict(target='LM6',phase='departing')
    elif guard=='moving':state.update(driving=True,task_status=2)
    elif guard=='camera':state['camera_dock_live_active']=True
    elif guard=='motor':state['motor_recovery_wait']=True
    elif guard=='emergency':state['emergency']='REMOTE'
    elif guard=='offline':state['online']=False
    elif guard=='dock_complete':b._completed_dock_waiting_ack=True
    b._handle_command(cur,cfg,state,row)
    assert not any(e['event']=='SQL_NEUTRAL_MOVE_RELEASE' for e in b.recent_events())


@pytest.mark.asyncio
@pytest.mark.parametrize('guard',['emergency','blocked','motor','task','moving','other_owner','new_move'])
async def test_adapter_handoff_preserves_actual_guards(monkeypatch,guard):
    import seer_client.sql_move_handoff as module
    c,s,charger=stopped_case(monkeypatch)
    native_wait=module.wait_robot_stopped
    async def quick(v,**kw):return await native_wait(v,guard=kw['guard'],timeout_s=.025)
    monkeypatch.setattr(module,'wait_robot_stopped',quick)
    if guard in {'emergency','blocked'}:setattr(c,'_'+guard,True)
    elif guard=='motor':c._motor_recovery_hold=True
    elif guard=='task':c._task_status=2
    elif guard=='moving':c._speed=.01
    elif guard=='other_owner':s._external_departure_reason='other external controller'
    else:
        async def change():s._external_departure_serial+=1
        c.status_service=SimpleNamespace(get_speed=change)
    before=list(c.io.calls)
    with pytest.raises(RuntimeError):await release(c,reason='test')
    assert s.external_departure_override and c.io.calls==before and charger.calls==[]


@pytest.mark.asyncio
async def test_handoff_requires_live_task_safety_and_two_speed_samples(monkeypatch):
    c,s,_=stopped_case(monkeypatch);events=[]
    async def sample(name):
        events.append(name)
        return dict(emergency=False,blocked=False,task_status=4,vx=0.,vy=0.,w=0.)
    def reader(name):
        async def read():return await sample(name)
        return read
    c.status_service=SimpleNamespace(**{name:reader(name)
        for name in ('get_emergency','get_blocked','get_task','get_speed')})
    assert await release(c,reason='verified') is True
    assert events==['get_emergency','get_blocked','get_task','get_speed','get_speed']
    assert not s.external_departure_override


@pytest.mark.asyncio
@pytest.mark.parametrize('method',['get_emergency','get_blocked','get_task'])
async def test_missing_live_safety_or_task_fields_never_clear_stale_hold(monkeypatch,method):
    c,s,_=stopped_case(monkeypatch)
    good=dict(emergency=False,blocked=False,task_status=4)
    c.status_service=SimpleNamespace(**{name:AsyncMock(return_value={} if name==method else good)
        for name in ('get_emergency','get_blocked','get_task')})
    with pytest.raises(RuntimeError,match='UNCONFIRMED'):
        await release(c,reason='missing fields')
    assert s.external_departure_override


@pytest.mark.asyncio
async def test_unknown_live_task_does_not_clear_hold_from_cached_ready_state(monkeypatch):
    c,s,_=stopped_case(monkeypatch)
    c.status_service=SimpleNamespace(get_task=AsyncMock(return_value={'task_status':9}))
    with pytest.raises(RuntimeError,match='UNCONFIRMED'):
        await release(c,reason='unknown task')
    assert s.external_departure_override and c._task_status==4


@pytest.mark.asyncio
async def test_auto_off_low_soc_never_creates_automatic_dock_task(monkeypatch):
    from seer_client.auto_charge import ChargerPreparationError
    c,s,charger=stopped_case(monkeypatch);s._external_departure_override=False
    s._auto_cycle_active=True
    for _ in range(3):await s.tick()
    assert s._dock_charge_task is None and not c.navigation.calls and not charger.calls
    with pytest.raises(ChargerPreparationError,match='AUTO_CHARGE_DISABLED'):
        await s._auto_dock_charge_sequence()
    assert not getattr(c,'_dock_flight',None)
