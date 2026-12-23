"""Offline overnight charge cycles, real feedback loss and manual repair."""
import asyncio
import json
import time
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import AsyncMock
import pytest
from test_clamp_charge_v48 import completed
from test_cp_auto_charge_policy import setup
from test_charger_alarm_departure_only import ALARM
from seer_client import verified_charge_keep as keep
from seer_client.status import SeerStatusService,write_controller_status_cache
from seer_client.charge_feedback import charging_sample
from seer_client.operator_charge_start import start,work_active


def advance(manager,seconds=11.):
    manager._charge_keep_at=0.
    manager._charge_keep_retry_at=0.
    manager._charge_keep_loss_since=time.monotonic()-seconds


@pytest.mark.asyncio
async def test_overnight_high91_then_low30_at_lm1_restarts_with_stale_manual_alarm(monkeypatch):
    c,s,pile=completed(monkeypatch)
    s.config=replace(s.config,low_soc=30.,high_soc=91.)
    s._manual_dock_charge_signal_armed=True
    c._battery=91.
    await s.tick()
    assert s._high_soc_stop_latched and s._actual_do_state(2) is False
    assert s._actual_do_state(5) is True and pile.current==0
    assert pile.calls==['stop_charge','automatic_mode']
    c._charging=False;c._battery=50.
    await s.tick()
    assert s._high_soc_stop_latched and 'start_charge' not in pile.calls
    c._battery=20.;c._controller_alarms=ALARM
    c._controller_alarms_at=time.monotonic()-36000.
    await s.tick()
    assert not s._high_soc_stop_latched
    assert s._cp_charge_started and s._actual_do_state(2) is True
    assert pile.calls[-3:]==['stop_charge','manual_mode','start_charge']
    assert c.navigation.calls==[] and s._actual_do_state(5) is True
    # START ACK and the pile output must not fabricate AMR charging.
    assert c._charging is False
    await s.tick()
    assert s._charge_keep_diagnostic['state']=='CHARGE_LOST'
    c._charging=True;advance(s)
    await s.tick()
    assert s._charge_keep_diagnostic['state']=='CHARGING'


@pytest.mark.asyncio
@pytest.mark.parametrize('current',[0.,2.])
async def test_running_latch_without_amr_charge_is_retried_and_not_reported_charging(monkeypatch,current):
    c,s,pile=completed(monkeypatch);c._charging=False;pile.current=current
    original=pile.read
    def running(*a,**kw):
        result=original(*a,**kw)
        result['status'].update(equipment_status='RUNNING',charging_mode='CHARGING')
        result['init_status']={'start_charging':True}
        return result
    monkeypatch.setattr('seer_client.charger_app_manual.read_charger_app_status',running)
    await s.tick()
    assert pile.calls==[] and s._charge_keep_diagnostic['state']=='CHARGE_LOST'
    advance(s);await s.tick()
    assert pile.calls==['start_charge'] and c._charging is False
    assert s._charge_keep_diagnostic['state']=='START_REQUESTED'
    # Failed actual charging remains visible and has a bounded retry interval.
    s._charge_keep_at=0.;await s.tick()
    assert pile.calls==['start_charge']
    advance(s);await s.tick()
    assert pile.calls==['start_charge','start_charge']


@pytest.mark.asyncio
async def test_actual_api1007_false_overrides_old_true_cache(monkeypatch):
    c,s,pile=completed(monkeypatch)
    c.status_service=SimpleNamespace(get_battery=AsyncMock(return_value={'charging':False}))
    advance(s);await s.tick()
    assert c._charging is True and pile.calls==['start_charge']
    assert s._charge_keep_diagnostic['amr_charging'] is False
    assert s._charge_keep_diagnostic['state']=='START_REQUESTED'


@pytest.mark.asyncio
async def test_stale_true_or_missing_api_field_does_not_prove_current_charging(monkeypatch):
    c,s,pile=completed(monkeypatch)
    c._charging_status_at=time.monotonic()-60.
    c.status_service=SimpleNamespace(get_battery=AsyncMock(return_value={'battery_level':.79}))
    await s.tick()
    assert s._charge_keep_diagnostic['amr_charging'] is None
    assert s._charge_keep_diagnostic['state']=='WAIT_AMR_FEEDBACK'
    assert pile.calls==[]


@pytest.mark.asyncio
async def test_live_true_present_before_dock_completion_does_not_require_a_rising_edge(monkeypatch):
    c,s,pile=completed(monkeypatch);c._charging_status_seq=3
    c._charging_status_at=time.monotonic()
    await s.tick();advance(s);await s.tick()
    assert s._charge_keep_diagnostic['state']=='CHARGING' and pile.calls==[]


@pytest.mark.asyncio
@pytest.mark.parametrize('ending',['high','operator','departure','blocked','emergency'])
async def test_termination_always_wins_over_lost_charge_restart(monkeypatch,ending):
    c,s,pile=completed(monkeypatch);c._charging=False;pile.current=0
    if ending=='high':c._battery=91.
    elif ending=='operator':s._operator_charge_stop=True
    elif ending=='departure':s.note_navigation_departure('LM6',source='new SQL move')
    else:setattr(c,'_'+ending,True)
    advance(s);await s.tick()
    assert 'start_charge' not in pile.calls


@pytest.mark.asyncio
async def test_motor_recovery_taking_over_during_query_pauses_without_stopping_saved_charger(monkeypatch):
    c,s,pile=completed(monkeypatch);c._charging=False;pile.current=0
    original=c.io.query
    async def query():
        result=await original();c.motor_recovery=SimpleNamespace(active=True);return result
    c.io.query=query
    await keep.tick(s)
    assert pile.calls==[] and (2,False) not in c.io.calls
    assert s._charge_keep_diagnostic['state']=='PAUSED'


@pytest.mark.asyncio
async def test_idle_completed_cycle_does_not_block_manual_repair(monkeypatch):
    c,s,pile=completed(monkeypatch);pile.current=0;c._charging=False
    s._operator_charge_stop=True;c._mode3_output_stop_requested=True
    monkeypatch.setattr(s,'start',lambda:None)
    assert s.auto_cycle_active and not work_active(c)
    message=await start(c)
    assert pile.calls==['start_charge'] and '실제 AMR 충전' in message
    assert not s._operator_charge_stop and not c._mode3_output_stop_requested
    assert c._charging is False and s._charge_keep_diagnostic['state']=='START_REQUESTED'


@pytest.mark.asyncio
async def test_manual_repair_never_overlaps_genuinely_running_docking(monkeypatch):
    c,s,pile=completed(monkeypatch);c._dock_charge_in_progress=True
    with pytest.raises(RuntimeError,match='실제 도킹'):await start(c)
    assert pile.calls==[]


@pytest.mark.asyncio
async def test_installed_manual_start_action_repairs_idle_completed_dock(monkeypatch):
    from test_sql_dock_landmark_v9 import adapter_for,action_for
    c,s,pile=completed(monkeypatch);pile.current=0;c._charging=False
    monkeypatch.setattr(s,'start',lambda:None)
    adapter=adapter_for(c)
    action=action_for(dict(actionId='manual-repair-1',actionType='seerStartCharging',actionParameters=[]))
    result=await adapter._action_registry.execute(action,adapter)
    assert result.status.value=='FINISHED' and '실제 AMR 충전' in result.description
    assert pile.calls==['start_charge'] and c._charging is False


@pytest.mark.asyncio
async def test_low_cp_preparation_resuming_during_manual_repair_cannot_turn_do2_off(monkeypatch):
    c,s,pile=setup(monkeypatch,manual=True,current=0)
    await c.io.set_do(2,True);c.io.calls.clear()
    s._auto_cycle_active=True
    cp_entered,cp_release,io_entered,io_release=[asyncio.Event() for _ in range(4)]
    async def cp_ready():
        cp_entered.set();await cp_release.wait();return True
    original=c.io.query
    async def query():
        io_entered.set();await io_release.wait();return await original()
    monkeypatch.setattr(s,'_cp_task_ready',cp_ready)
    monkeypatch.setattr(c.io,'query',query)
    monkeypatch.setattr(s,'start',lambda:None)
    auto=asyncio.create_task(s.tick());manual=None
    try:
        await asyncio.wait_for(cp_entered.wait(),2.)
        manual=asyncio.create_task(start(c))
        await asyncio.wait_for(io_entered.wait(),2.)
        with pytest.raises(RuntimeError,match='실제 도킹'):await start(c)
        cp_release.set();await asyncio.wait_for(auto,2.)
        assert (2,False) not in c.io.calls and pile.calls==[]
    finally:
        cp_release.set();io_release.set()
        await asyncio.gather(auto,*([manual] if manual else []),return_exceptions=True)
    assert manual is not None and manual.exception() is None
    assert pile.calls==['start_charge'] and not work_active(c)


@pytest.mark.asyncio
async def test_direct_cp_ack_is_watched_without_creating_dock_or_navigation(monkeypatch):
    c,s,pile=setup(monkeypatch)
    await s.tick();assert s._cp_charge_started and c._charging is False
    await s.tick();assert s._charge_keep_diagnostic['state']=='CHARGE_LOST'
    advance(s);await s.tick()
    assert pile.calls.count('start_charge')==2 and not c.navigation.calls
    assert not s._dock_charge_verified and c._charging is False


@pytest.mark.parametrize('invalid',['false','true',None,[],{},2])
def test_malformed_charging_field_never_advances_proof_timestamp(monkeypatch,invalid):
    c,_,_=completed(monkeypatch);c._charging=False;c._charging_status_at=1.
    SeerStatusService(c)._apply_battery({'charging':invalid})
    assert c._charging is False and c._charging_status_at==1.


def test_api_error_cannot_supply_charging_or_soc_proof(monkeypatch):
    c,_,_=completed(monkeypatch);c._charging=False;c._charging_status_at=1.
    SeerStatusService(c)._apply_battery({'ret_code':5,'charging':True,'battery_level':.91})
    assert c._charging is False and c._charging_status_at==1. and c._battery==79.


def test_status_distinguishes_live_task_from_completed_maintenance_and_keeps_events(monkeypatch,tmp_path):
    c,s,_=completed(monkeypatch)
    s._charge_keep_diagnostic=dict(state='CHARGE_LOST',amr_charging=False)
    output=tmp_path/'seer-controller-status.json'
    write_controller_status_cache(output,c)
    data=json.loads(output.read_text(encoding='utf-8'))
    assert data['auto_charge_cycle_active'] is True and data['auto_charge_work_active'] is False
    assert data['auto_charge_live_charging']['state']=='CHARGE_LOST'


def test_charge_event_log_records_real_feedback_and_off_intent_separately(monkeypatch,tmp_path):
    from seer_client.charge_watch_log import observation
    c,s,_=completed(monkeypatch)
    monkeypatch.setenv('SEER_STATUS_CACHE_PATH',str(tmp_path/'status.json'))
    report=dict(state='CHARGE_LOST',amr_charging=False,do2=True,message='AMR 충전 끊김')
    observation(s,report);observation(s,report)
    s.record_charge_off('HIGH_SOC','High SOC 정상 종료 요청')
    lines=next(tmp_path.glob('charge-watch.????-??-??.jsonl')).read_text(encoding='utf-8').splitlines()
    events=[json.loads(line) for line in lines]
    assert [e['kind'] for e in events]==['LIVE_CHARGE','OFF_REQUEST']
    assert events[0]['detail']['amr_charging'] is False


@pytest.mark.asyncio
async def test_failed_io_read_cannot_use_old_on_cache_to_restart_charger(monkeypatch):
    c,s,pile=completed(monkeypatch);pile.current=0;c._charging=False
    c.io.query=AsyncMock(return_value={'ret_code':5})
    advance(s);await s.tick()
    assert pile.calls==[] and c.io.calls==[]
    assert s._charge_keep_diagnostic['state']=='PAUSED'
    assert '실출력 미확인' in s._charge_keep_status


@pytest.mark.asyncio
async def test_start_rejection_is_visible_and_does_not_fabricate_charging(monkeypatch):
    c,s,pile=completed(monkeypatch);pile.current=0;c._charging=False
    monkeypatch.setattr('seer_client.charger_app_manual.send_charger_control',
        lambda *a,**kw:dict(acknowledged=False,ret_code=7))
    await s.tick()
    assert s._charge_keep_diagnostic['state']=='WAIT_RETRY'
    assert 'START API 미수락' in s._charge_keep_status and c._charging is False


@pytest.mark.asyncio
async def test_direct_cp_confirmation_requires_current_amr_charge_not_just_pile_current(monkeypatch):
    from seer_client.direct_charge_confirmation import confirm
    c,s,pile=completed(monkeypatch)
    c.status_service=SimpleNamespace(get_battery=AsyncMock(return_value={'charging':False}))
    with pytest.raises(RuntimeError,match='UNCONFIRMED'):await confirm(s,timeout_s=.1)
    c.status_service.get_battery=AsyncMock(return_value={'charging':True})
    assert '실제 충전 확인' in await confirm(s,timeout_s=.1)
