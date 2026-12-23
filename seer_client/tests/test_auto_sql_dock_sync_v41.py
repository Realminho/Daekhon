import asyncio
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import AsyncMock
import pytest
from seer_client import dock_coordination as shared
from test_sql_live_row_v40 import case

DONE='dock_charge 완료: charging=true 확인, DO2 ON · DO5 도킹 상태 반영'


@pytest.mark.asyncio
@pytest.mark.parametrize('first',['AUTO_CHARGE','CAMERA_SQL'])
async def test_shared_owner_reserves_before_auto_readback_and_runs_only_one_operation(first):
    c=SimpleNamespace();entered=asyncio.Event();release=asyncio.Event();calls=[]
    async def operation():calls.append(first);entered.set();await release.wait();return DONE
    owner=asyncio.create_task(shared.run(c,source=first,mode='mode3',action_id='owner',operation=operation))
    await entered.wait()
    other='CAMERA_SQL' if first=='AUTO_CHARGE' else 'AUTO_CHARGE'
    forbidden=AsyncMock(side_effect=AssertionError('duplicate charger preparation'))
    follower=asyncio.create_task(shared.run(c,source=other,mode='mode6',action_id='follower',operation=forbidden))
    await asyncio.sleep(0)
    assert shared.snapshot(c)['source']==first and shared.snapshot(c)['followers']==1
    release.set();assert await owner==await follower==DONE
    assert calls==[first] and forbidden.await_count==0 and shared.snapshot(c)['state']=='SUCCESS'


@pytest.mark.asyncio
async def test_cancelling_follower_does_not_cancel_owner_and_owner_failure_reaches_other_followers():
    c=SimpleNamespace();entered=asyncio.Event();release=asyncio.Event()
    async def operation():entered.set();await release.wait();raise RuntimeError('physical BLOCKED')
    owner=asyncio.create_task(shared.run(c,source='AUTO_CHARGE',mode='m',action_id='a',operation=operation))
    await entered.wait()
    follower=asyncio.create_task(shared.run(c,source='CAMERA_SQL',mode='m',action_id='s',operation=AsyncMock()))
    second=asyncio.create_task(shared.run(c,source='CAMERA_SQL',mode='m',action_id='s2',operation=AsyncMock()))
    await asyncio.sleep(0);follower.cancel()
    with pytest.raises(asyncio.CancelledError):await follower
    assert not owner.done()
    release.set()
    for task in [owner,second]:
        with pytest.raises(RuntimeError,match='physical BLOCKED'):await task
    assert shared.snapshot(c)['state']=='FAILED' and shared.active(c) is None


def auto_state(s,phase='RUNNING',session='auto-1'):
    s['dock_coordination']=dict(source='AUTO_CHARGE',session=session,state=phase,
        mode='marker_charge_creep',result=DONE if phase=='SUCCESS' else None,message='test '+phase)


def test_auto_only_dock_mirrors_progress_and_holds_completion_until_explicit_clear(tmp_path):
    calls=[];b,cfg,s,row,cur=case(tmp_path,lambda key:(calls.append(1) or True,'ok','unused'))
    auto_state(s);b._handle_command(cur,cfg,s,row)
    assert row['amr_moving'] is True and not row['amr_move_complete'] and calls==[]
    auto_state(s,'SUCCESS');b._handle_command(cur,cfg,s,row)
    assert not row['amr_moving'] and row['amr_move_complete'] is True
    for _ in range(3):b._handle_command(cur,cfg,s,row)
    assert row['amr_move_complete'] is True and not row['amr_move'] and row['amr_targetP']==''
    row['amr_move_complete']=False;b._handle_command(cur,cfg,s,row)
    assert not row['amr_move_complete'] and b.status()['auto_dock_sync']=={}
    assert not any('SET amr_move=' in sql or 'SET amr_docking=' in sql or 'SET amr_targetP=' in sql for sql,_ in cur.calls)


def test_sql_dock_during_auto_joins_without_dispatch_and_uses_standard_ack(tmp_path):
    calls=[];b,cfg,s,row,cur=case(tmp_path,lambda key:(calls.append(1) or True,'ok','unused'))
    row.update(amr_move=True,amr_targetP='DOCK');auto_state(s)
    b._handle_command(cur,cfg,s,row);assert calls==[] and row['amr_moving']
    auto_state(s,'SUCCESS');b._handle_command(cur,cfg,s,row)
    assert row['amr_move_complete'] is True and row['amr_move'] is True and row['amr_targetP']=='DOCK'
    b._handle_command(cur,cfg,s,row);assert row['amr_move_complete'] is True
    row.update(amr_move=False,amr_targetP='');b._handle_command(cur,cfg,s,row)
    assert row['amr_move_complete'] is False and not b._release_after_commit_reason


def test_auto_failure_never_marks_complete_and_sql_cancel_is_sent_once(tmp_path):
    b,cfg,s,row,cur=case(tmp_path,lambda key:pytest.fail('duplicate dock'))
    cancels=[];b._dock_cancel_sender=lambda key:(cancels.append(1) or True,'cancel sent','cancel-1')
    row.update(amr_move=True,amr_targetP='Dock');auto_state(s)
    b._handle_command(cur,cfg,s,row);row['amr_move']=False
    b._handle_command(cur,cfg,s,row);b._handle_command(cur,cfg,s,row)
    assert cancels==[1]
    auto_state(s,'CANCELLED');b._handle_command(cur,cfg,s,row)
    assert row['amr_move_complete'] is False and row['amr_moving'] is False
    assert b.recent_events()[0]['event']=='AUTO_DOCK_FAILED'


def test_auto_completion_does_not_block_next_non_dock_command(tmp_path):
    b,cfg,s,row,cur=case(tmp_path,lambda key:pytest.fail('duplicate dock'))
    auto_state(s);b._handle_command(cur,cfg,s,row)
    auto_state(s,'SUCCESS');b._handle_command(cur,cfg,s,row)
    sent=[];b._command_sender=lambda key,target:(sent.append(target) or True,'ok','path-1')
    row.update(amr_move=True,amr_targetP='LM2');b._handle_command(cur,cfg,s,row)
    assert row['amr_move_complete'] is False and sent==['LM2']


@pytest.mark.asyncio
@pytest.mark.parametrize('first',['auto','sql'])
async def test_actual_auto_and_sql_handler_overlap_at_charger_preparation(monkeypatch,first):
    from test_cp_auto_charge_policy import setup
    from test_sql_dock_landmark_v9 import adapter_for,action_for,sql_payload
    c,s,_=setup(monkeypatch,enabled=True)
    s.config=replace(s.config,dock_charge_landmark='LM7')
    c.control=object();c._station=c._vda_node='LM7';c._map_nodes['LM7']=(3.,2.,0.)
    entered=asyncio.Event();release=asyncio.Event();prepare=[];docks=[]
    async def ensure():prepare.append(1);entered.set();await release.wait()
    s._ensure_charger_automatic=ensure
    async def dock(*a,**kw):docks.append(kw);c._charging=True;return DONE
    monkeypatch.setattr('seer_client.dock_charge.run_dock_charge',dock)
    adapter=adapter_for(c)
    async def sql():return await adapter._action_registry.execute(action_for(sql_payload()),adapter)
    if first=='auto':
        owner=asyncio.create_task(s._auto_dock_charge_sequence());s._dock_charge_task=owner
        await entered.wait();follower=asyncio.create_task(sql())
    else:
        owner=asyncio.create_task(sql());await entered.wait()
        follower=asyncio.create_task(s._auto_dock_charge_sequence());s._dock_charge_task=follower
    await asyncio.sleep(.06);assert len(prepare)==1 and not docks
    release.set();results=await asyncio.gather(owner,follower)
    assert len(prepare)==len(docks)==1 and s._dock_charge_verified
    sql_result=results[1] if first=='auto' else results[0]
    assert sql_result.status.value=='FINISHED' and sql_result.description==DONE


@pytest.mark.asyncio
async def test_auto_policy_does_not_touch_outputs_during_sql_preparation(monkeypatch):
    from test_cp_auto_charge_policy import setup
    c,s,_=setup(monkeypatch,enabled=True)
    entered=asyncio.Event();release=asyncio.Event()
    async def op():entered.set();await release.wait();return DONE
    owner=asyncio.create_task(shared.run(c,source='CAMERA_SQL',mode='marker_charge_creep',action_id='sql',operation=op))
    await entered.wait();s._set_do=AsyncMock(side_effect=AssertionError('policy output during shared dock'))
    s._tick_manual_charger_error=AsyncMock(side_effect=AssertionError('policy charger during shared dock'))
    await s.tick();assert '도킹 진행 중' in s.decision_reason
    release.set();await owner
