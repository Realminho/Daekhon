"""Interleave the real Auto Charge supervisor with the real motor pulse FSM."""
import asyncio
import time
from dataclasses import replace
import pytest
from test_motor_pulse_release_v37 import coupled
from seer_client import motor_soft_pulse


async def held(c,w):
    c.motor_recovery.observe();await w.on_event.wait()
    while c._motor_recovery_status['state']!='SOFT_ESTOP_HOLD':await asyncio.sleep(.001)


@pytest.mark.asyncio
@pytest.mark.parametrize('drop',[False,True])
async def test_auto_charge_ticks_during_owned_emergency_do_not_change_do2_target_off(monkeypatch,drop):
    c,w,actual,charger=coupled(monkeypatch)
    monkeypatch.setattr(motor_soft_pulse,'HOLD_S',.1)
    c._charging = c._location_known = True
    c.auto_charge.confirm_camera_charge()
    c.auto_charge.config=replace(c.auto_charge.config,enabled=True,high_soc=91.);c._battery=65.
    await held(c,w)
    assert c._physical_emergency and c._soft_emergency and c._driver_emergency
    if drop:actual.update({2:False,5:False});charger.current=0;c._charging=False
    for _ in range(3):
        await c.auto_charge.tick()
        assert c._dock_motor_charger_hold['armed']
        assert c.motor_recovery.outputs.targets[2] is True
    await c.motor_recovery.task
    assert c._motor_recovery_status['state']=='RECOVERED'
    assert actual=={2:True,5:True} and c._dock_motor_charger_hold['state']=='VERIFIED'
    assert charger.calls==(['start_charge'] if drop else [])
    assert c.auto_charge.last_charge_off=={}


@pytest.mark.asyncio
@pytest.mark.parametrize('ending',['high_soc','departure','operator'])
async def test_real_normal_endings_during_recovery_still_cancel_charge_intent(monkeypatch,ending):
    c,w,actual,charger=coupled(monkeypatch)
    monkeypatch.setattr(motor_soft_pulse,'HOLD_S',.07)
    c._charging=True;c.auto_charge.config=replace(c.auto_charge.config,enabled=True,high_soc=91.);c._battery=65.
    await held(c,w)
    if ending=='high_soc':c._battery=91.
    elif ending=='departure':c.auto_charge._external_departure_override=True
    else:await c.send_command('stop')
    await c.auto_charge.tick();await c.motor_recovery.task
    assert not c._dock_motor_charger_hold['armed']
    assert c.motor_recovery.outputs.targets[2] is False and 'start_charge' not in charger.calls
    reason=c.auto_charge.last_charge_off['reason']
    assert reason=='HIGH_SOC' if ending=='high_soc' else reason.startswith('MOTOR_HOLD_END_')


@pytest.mark.asyncio
async def test_transient_cached_motion_pauses_and_does_not_permanently_cancel_hold(monkeypatch):
    c,w,actual,charger=coupled(monkeypatch)
    c._charging=True;c.motor_recovery.observe();await c.motor_recovery.task
    c._vx=c.position_from_native(.02)
    await c.auto_charge.tick()
    assert c._dock_motor_charger_hold['armed'] and c._dock_motor_charger_hold['state']=='VERIFIED'
    assert actual[2] is True and charger.calls==[] and c.auto_charge.last_charge_off=={}
    await c.motor_recovery._safe_and_stopped(samples=1)
    assert c._vx==0.
    await c.auto_charge.tick()
    assert c._dock_motor_charger_hold['armed'] and actual[2] is True


@pytest.mark.asyncio
async def test_stopped_charger_with_old_start_bit_requires_real_restart_after_charging_seen(monkeypatch):
    import seer_client.charger_app_manual as app
    from seer_client.motor_charge_watch import tick
    c,w,actual,charger=coupled(monkeypatch)
    c._charging=True;c.motor_recovery.observe();await c.motor_recovery.task
    read=charger.read
    def stale_start(*a,**kw):
        value=read(*a,**kw)
        value['response_json']['init_status']={'start_charging':True,'stop_charging':False}
        return value
    monkeypatch.setattr(app,'read_charger_app_status',stale_start)
    charger.current=0;c._charging=False
    await tick(c.motor_recovery)
    assert charger.calls==['start_charge'] and charger.current==2 and actual[2] is True


@pytest.mark.asyncio
@pytest.mark.parametrize('other_fault',[False,True])
async def test_changed_52135_description_uses_only_existing_incident_motor_readback(monkeypatch,other_fault):
    from test_motor_recovery_v20 import alarm
    c,w,actual,charger=coupled(monkeypatch);request=w.request;on_count=0
    async def changed(api,body,**kw):
        nonlocal on_count
        result=await request(api,body,**kw)
        if int(api)==6004 and body['status']:
            on_count+=1
            if on_count==1:
                w.alarms=alarm('driver fault 0x2001' if other_fault else 'Motor fault reset pending')
        return result
    w.request=changed
    c.motor_recovery.observe();await c.motor_recovery.task
    if other_fault:
        assert c._motor_recovery_status['state']=='FAILED'
    else:
        assert c._motor_recovery_status['state']=='RECOVERED'
        assert c._motor_recovery_status['alarm_description_fallback']['validated_incident_motors']
    assert [b['status'] for a,b in w.sent if a==6004]==[True,False]
    assert not any(a in {4151,6201} for a,_ in w.sent)


@pytest.mark.asyncio
async def test_do2_off_command_and_charger_stop_have_a_visible_off_reason(monkeypatch):
    from seer_client.mode3_charger import stop_manual_contact_charger
    c,w,actual,charger=coupled(monkeypatch)
    await c.send_command('set_do',id=2,status=False)
    assert c.auto_charge.last_charge_off['reason']=='DO2_OFF_COMMAND'
    await stop_manual_contact_charger(c,timeout_s=1.)
    assert c.auto_charge.last_charge_off['reason']=='DOCK_CHARGER_STOP_REQUEST'


@pytest.mark.asyncio
async def test_production_five_second_delay_five_second_hold_and_fifteen_second_observation(monkeypatch):
    assert motor_soft_pulse.INITIAL_DELAY_S==5. and motor_soft_pulse.HOLD_S==5. and motor_soft_pulse.VERIFY_S==15.
    c,w,actual,charger=coupled(monkeypatch)
    monkeypatch.setattr(motor_soft_pulse,'INITIAL_DELAY_S',5.)
    monkeypatch.setattr(motor_soft_pulse,'HOLD_S',5.)
    monkeypatch.setattr(motor_soft_pulse,'VERIFY_S',15.)
    started=time.monotonic()
    c.motor_recovery.observe();await asyncio.wait_for(c.motor_recovery.task,28.)
    assert c._motor_recovery_status['state']=='RECOVERED'
    assert w.pulses[0][1]-started>=5.
    assert w.pulses[1][1]-w.pulses[0][1]>=5.
    assert time.monotonic()-w.pulses[1][1]>=15.
    assert c.motor_recovery._names()==('Motor','Motor1')
