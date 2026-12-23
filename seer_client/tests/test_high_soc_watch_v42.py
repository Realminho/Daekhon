from dataclasses import replace
from unittest.mock import AsyncMock
import pytest
from test_cp_auto_charge_policy import setup
from seer_client.high_soc_watch import restart_blocked,guard_start


def charging(monkeypatch):
    c,s,pile=setup(monkeypatch,enabled=True,manual=True,current=2)
    s.config=replace(s.config,high_soc=91.)
    s._dock_charge_verified=s._auto_cycle_active=True
    c._charging=True;c._battery=91.
    return c,s,pile


@pytest.mark.asyncio
async def test_high91_then_actual_charger_restarts_at100_is_stopped_again(monkeypatch):
    c,s,pile=charging(monkeypatch);await s.tick()
    assert pile.calls==['stop_charge','automatic_mode'] and pile.current==0
    assert s._high_soc_stop_status['state']=='VERIFIED'
    pile.current=2;c._charging=True;c._battery=100.;s._high_soc_check_at=-float('inf')
    await s.tick()
    assert pile.current==0 and pile.calls==['stop_charge','automatic_mode']*2
    assert s._high_soc_restart_count==1 and restart_blocked(c)
    assert not any(x=='start_charge' for x in pile.calls)


@pytest.mark.asyncio
async def test_stale_true_battery_charging_does_not_repeat_stop_when_physical_output_stays_off(monkeypatch):
    c,s,pile=charging(monkeypatch);await s.tick();before=list(pile.calls)
    for _ in range(3):
        c._charging=True;s._high_soc_check_at=-float('inf');await s.tick()
    assert pile.current==0 and pile.calls==before and s._high_soc_stop_status['state']=='VERIFIED'


@pytest.mark.asyncio
async def test_stop_latch_survives_soc_below_high_and_releases_only_for_next_low_cycle(monkeypatch):
    c,s,pile=charging(monkeypatch);await s.tick()
    c._battery=90.;pile.current=2;s._high_soc_check_at=-float('inf');await s.tick()
    assert pile.current==0 and restart_blocked(c)
    with pytest.raises(RuntimeError,match='HIGH_SOC_STOP_LATCHED'):s.begin_camera_dock_session()
    c._charging=False;c._battery=20.;await s.tick()
    assert not restart_blocked(c) and pile.calls[-3:]==['stop_charge','manual_mode','start_charge']


@pytest.mark.asyncio
async def test_fresh_io_feedback_overrides_old_off_cache(monkeypatch):
    c,s,pile=charging(monkeypatch);await s.tick();hardware=[True]
    real=c.io.set_do
    async def set_do(channel,value):
        await real(channel,value)
        if channel==2:hardware[0]=value
        return {'ret_code':0}
    async def query():
        c.io.cache.latest={'DO':[{'id':2,'status':hardware[0],'valid':True}]}
        return c.io.cache.latest
    c.io.query=query;c.io.set_do=set_do
    s._high_soc_check_at=-float('inf');await s.tick()
    assert hardware[0] is False and s._high_soc_stop_status['do_state'] is False


@pytest.mark.asyncio
async def test_do5_monitor_failure_cannot_skip_high_soc_charger_stop(monkeypatch):
    c,s,pile=charging(monkeypatch)
    s._update_docked_signal=AsyncMock(side_effect=RuntimeError('DO5 write failed'))
    await s.tick()
    assert pile.current==0 and 'stop_charge' in pile.calls and s._high_soc_stop_latched


@pytest.mark.asyncio
async def test_stale_completed_camera_ownership_does_not_defer_high_forever(monkeypatch):
    c,s,pile=charging(monkeypatch)
    c._dock_charge_in_progress=False;c._mode3_camera_motion_owned=True
    c._mode3_output_owner=dict(active=True,action_id='old-completed')
    await s.tick()
    assert pile.current==0 and not c._mode3_output_owner['active'] and not c._mode3_camera_motion_owned


@pytest.mark.asyncio
async def test_genuine_active_insertion_keeps_existing_defer_policy(monkeypatch):
    c,s,pile=charging(monkeypatch)
    c._dock_charge_in_progress=True;c._dock_charge_camera_aligned=True;c._mode3_camera_motion_owned=True
    c._mode3_output_owner=dict(active=True,action_id='active')
    await s.tick()
    assert pile.current==2 and pile.calls==[] and not getattr(s,'_high_soc_stop_latched',False)


@pytest.mark.asyncio
async def test_low_soc_does_not_affect_manual_charge_when_auto_disabled(monkeypatch):
    c,s,pile=charging(monkeypatch);s.config=replace(s.config,enabled=False)
    await s.tick()
    assert pile.current==2 and not getattr(s,'_high_soc_stop_latched',False)


@pytest.mark.asyncio
async def test_latched_high_blocks_motor_restart_even_after_soc_dips_below_high(monkeypatch):
    from test_motor_pulse_release_v37 import coupled
    from seer_client import dock_motor_charger_hold as hold
    c,w,actual,pile=coupled(monkeypatch)
    c.auto_charge.config=replace(c.auto_charge.config,enabled=True,high_soc=91.)
    c.auto_charge._high_soc_stop_latched=True;c._battery=90.
    assert not hold.allowed(c,c._dock_motor_charger_hold)
    with pytest.raises(RuntimeError,match='HIGH_SOC_STOP_LATCHED'):guard_start(c)
    assert pile.calls==[]


@pytest.mark.asyncio
async def test_high_shutdown_failure_is_pending_and_retry_not_success(monkeypatch):
    c,s,pile=charging(monkeypatch)
    s._request_automatic_charger_mode=AsyncMock(side_effect=RuntimeError('charger rejected'))
    await s.tick()
    assert not s._high_soc_restore_done and s._high_soc_stop_status['state']=='WAIT_VERIFY'
    count=s._request_automatic_charger_mode.await_count
    await s.tick();assert s._request_automatic_charger_mode.await_count==count


@pytest.mark.asyncio
async def test_failed_fresh_io_is_not_reported_as_verified_from_old_off_cache(monkeypatch):
    c,s,pile=charging(monkeypatch);await s.tick()
    c.io.query=AsyncMock(return_value={'ret_code':5})
    s._high_soc_check_at=-float('inf');await s.tick()
    assert s._high_soc_stop_status['state']=='WAIT_VERIFY'
    assert s._high_soc_stop_status['do_state'] is None and pile.current==0


@pytest.mark.asyncio
async def test_manual_charger_alarm_does_not_skip_high_stop(monkeypatch):
    c,s,pile=charging(monkeypatch)
    c._controller_alarms={'errors':[{'code':52204,'desc':'manual -3'}]}
    await s.tick()
    assert pile.current==0 and s._high_soc_restore_done and s._high_soc_stop_latched


@pytest.mark.asyncio
async def test_high_during_actual_motor_pulse_stops_charger_and_prevents_saved_do2_on(monkeypatch):
    from test_motor_pulse_release_v37 import coupled
    from test_motor_charge_race_v38 import held
    from seer_client import motor_soft_pulse
    c,w,actual,pile=coupled(monkeypatch)
    c.auto_charge.config=replace(c.auto_charge.config,enabled=True,high_soc=91.)
    c._battery_known=True;c._battery=65.;c._charging=True
    monkeypatch.setattr(motor_soft_pulse,'HOLD_S',.1)
    await held(c,w);c._battery=91.
    await c.auto_charge.tick();await c.motor_recovery.task
    assert c.auto_charge._high_soc_stop_latched and not c._dock_motor_charger_hold['armed']
    assert c.motor_recovery.outputs.targets[2] is False and actual[2] is False and actual[5] is True
    assert pile.current==0 and 'start_charge' not in pile.calls


@pytest.mark.asyncio
async def test_motion_feedback_delays_auto_mode_but_does_not_skip_charger_stop(monkeypatch):
    c,s,pile=charging(monkeypatch);c._speed=.01
    await s.tick()
    assert pile.current==0 and pile.calls==['stop_charge']
    assert not s._high_soc_restore_done and s._high_soc_stop_status['state']=='WAIT_VERIFY'


@pytest.mark.asyncio
async def test_do5_stays_on_at_actual_completed_pin_pose_after_high_even_outside_map_cp(monkeypatch):
    c,s,pile=charging(monkeypatch)
    c._x=1.025 # 25 mm from map CP, beyond the old 15 mm release radius.
    s.confirm_camera_charge()
    await s.tick();c._charging=False
    for _ in range(3):await s.tick()
    assert pile.current==0 and s.dock_latched
    assert (5,True) in c.io.calls and (5,False) not in c.io.calls


@pytest.mark.asyncio
async def test_do5_releases_only_after_measured_departure_from_completed_pose(monkeypatch):
    c,s,pile=charging(monkeypatch);c._x=1.025;s.confirm_camera_charge()
    await s.tick();c._charging=False
    await s.tick();assert s.dock_latched
    c._x+=.020
    await s.tick();assert s.dock_latched
    await s.tick();assert not s.dock_latched and c.io.calls[-1]==(5,False)
    assert pile.current==0
