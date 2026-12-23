"""Auto OFF removes SOC decisions, not docking or incident charge restoration."""
import time
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest

from test_clamp_charge_v48 import completed
from test_dock_soc_policy_v45 import sample
from test_auto_sql_dock_sync_v41 import DONE
from seer_client import dock_charge_policy as policy
from seer_client.high_soc_watch import restart_blocked


@pytest.mark.asyncio
@pytest.mark.parametrize('soc',[10.,90.,91.,100.,None])
@pytest.mark.parametrize('stale_latch',[False,True])
async def test_off_completed_charge_never_stops_for_soc_or_old_high_latch(monkeypatch,soc,stale_latch):
    c,s,pile=completed(monkeypatch,enabled=False)
    c._battery=soc;c._battery_known=soc is not None
    s._high_soc_stop_latched=stale_latch
    s._high_soc_restore_required=stale_latch
    s._high_soc_restore_done=False
    for _ in range(3):await s.tick()
    assert pile.calls==[] and pile.current==2
    assert s._actual_do_state(2) is True and s._actual_do_state(5) is True
    assert not s.last_charge_off and not restart_blocked(c)
    assert s._high_soc_stop_status['state']=='DISABLED'
    assert s._dock_charge_verified and policy.maintaining(c)


@pytest.mark.asyncio
@pytest.mark.parametrize('position',['LM1','LM6','LM5'])
@pytest.mark.parametrize('soc',[10.,91.,100.])
async def test_off_low_and_high_cannot_start_an_idle_charge_or_navigation(monkeypatch,position,soc):
    from test_low_soc_sql_v44 import build
    c,s,pile=build(monkeypatch,point=position,soc=soc,enabled=False)
    dock=AsyncMock(side_effect=AssertionError('SOC must not create a Dock'))
    monkeypatch.setattr('seer_client.dock_charge.run_dock_charge',dock)
    for _ in range(3):await s.tick()
    assert not pile.calls and not c.navigation.calls and not s._cp_charge_started
    assert s._dock_charge_task is None and dock.await_count==0
    assert (2,True) not in c.io.calls and (2,False) not in c.io.calls


@pytest.mark.asyncio
@pytest.mark.parametrize('soc',[100.,None])
async def test_off_manual_start_and_existing_charge_repair_ignore_soc(monkeypatch,soc):
    from seer_client.operator_charge_start import start
    c,s,pile=completed(monkeypatch,enabled=False)
    c._battery=soc;c._battery_known=soc is not None
    s._high_soc_stop_latched=True;pile.current=0;c._charging=False
    monkeypatch.setattr(s,'start',lambda:None)
    await start(c)
    assert pile.calls==['start_charge'] and s._actual_do_state(2) is True
    assert not restart_blocked(c) and c._charging is False
    # A START ACK remains distinct from actual AMR charging.
    assert s._charge_keep_diagnostic['state']=='START_REQUESTED'


@pytest.mark.asyncio
@pytest.mark.parametrize('signal',['do2','charger','both'])
async def test_off_completed_dock_repairs_only_existing_lost_charge(monkeypatch,signal):
    c,s,pile=completed(monkeypatch,enabled=False)
    c._battery=100.;c._battery_last_accepted_at=0.
    if signal in {'do2','both'}:
        await c.io.set_do(2,False);s._charge_do_state=None
    if signal in {'charger','both'}:pile.current=0
    c._charging=False
    s._charge_keep_loss_since=time.monotonic()-6.
    await s.tick()
    assert pile.calls==['start_charge'] and pile.current==2
    assert s._actual_do_state(2) is True and s._actual_do_state(5) is True


@pytest.mark.asyncio
@pytest.mark.parametrize('soc',[100.,None])
async def test_off_motor_reset_restores_do2_and_start_without_soc_then_retires(monkeypatch,soc):
    from test_motor_pulse_release_v37 import coupled
    from seer_client.motor_charge_watch import tick
    c,w,actual,pile=coupled(monkeypatch)
    s=c.auto_charge;s.config=replace(s.config,enabled=False,high_soc=91.)
    c._battery=soc;c._battery_known=soc is not None
    c._battery_last_accepted_at=0.;s._high_soc_stop_latched=True
    w.battery_payload={'ret_code':0,'charging':False}
    request=w.request
    async def dropped(api,body,**kw):
        result=await request(api,body,**kw)
        if int(api)==6004 and body['status']:
            actual[2]=False;pile.current=0;c._charging=False
        return result
    w.request=dropped
    c.motor_recovery.observe();await c.motor_recovery.task
    assert c._motor_recovery_status['state']=='RECOVERED'
    assert actual[2] is True and actual[5] is True and pile.calls==['start_charge']
    assert s._motor_restore_soc_decision['soc_control_enabled'] is False
    hold=c._dock_motor_charger_hold;r=c.motor_recovery
    c._charging=True;c._charging_status_at=time.monotonic()
    await tick(r)
    hold['post_restore_good_since']=time.monotonic()-5.01
    hold['post_restore_last_verified']=time.monotonic();r._charge_watch_at=-float('inf')
    await tick(r)
    assert hold['restoration_completed'] and not hold['retained']
    before=list(pile.calls)
    for _ in range(3):r._charge_watch_at=-float('inf');await tick(r)
    assert pile.calls==before


@pytest.mark.asyncio
@pytest.mark.parametrize('reason',['operator','departure'])
async def test_off_motor_charge_restore_still_obeys_explicit_end(monkeypatch,reason):
    c,s,_=sample(monkeypatch,100.,False)
    c._dock_soc_policy=dict(active=False,completed=True,maintain=True)
    if reason=='operator':s._operator_charge_stop=True
    else:s._external_departure_override=True
    assert await policy.refresh_soc(c)=='STOP_END'
    with pytest.raises(RuntimeError,match='STOP_END'):policy.guard_motor_start(c)


@pytest.mark.asyncio
async def test_enabling_checkbox_again_applies_high_to_an_existing_dock(monkeypatch):
    c,s,pile=completed(monkeypatch,enabled=False);c._battery=100.
    await s.tick();assert pile.calls==[]
    s.config=replace(s.config,enabled=True)
    await s.tick()
    assert pile.calls==['stop_charge','automatic_mode']
    assert pile.current==0 and s._actual_do_state(2) is False
    assert s._actual_do_state(5) is True and restart_blocked(c)


@pytest.mark.asyncio
async def test_disabling_checkbox_does_not_start_or_stop_an_old_high_stopped_session(monkeypatch):
    c,s,pile=completed(monkeypatch);c._battery=91.
    await s.tick();assert s._high_soc_stop_latched and pile.current==0
    s.config=replace(s.config,enabled=False)
    before=list(pile.calls);c._battery=10.;c._charging=False
    for _ in range(3):await s.tick()
    assert pile.calls==before and pile.current==0 and not c.navigation.calls
    assert s._actual_do_state(2) is False and s._actual_do_state(5) is True
    assert not restart_blocked(c)


@pytest.mark.asyncio
async def test_off_high_helper_cannot_send_soc_stop_or_rewrite_recovery_targets(monkeypatch):
    from seer_client.high_soc_watch import tick,_stop_only
    c,s,pile=completed(monkeypatch,enabled=False);c._battery=100.
    outputs=SimpleNamespace(active=True,targets={2:True,5:True})
    c.motor_recovery=SimpleNamespace(active=True,outputs=outputs)
    s._high_soc_stop_latched=True
    assert await tick(s) is False
    await s._finish_high_soc_charge();await _stop_only(s)
    policy.mark_high_stop(c)
    assert outputs.targets=={2:True,5:True} and pile.calls==[]
    assert policy.motor_decision(c)=='KEEP'
