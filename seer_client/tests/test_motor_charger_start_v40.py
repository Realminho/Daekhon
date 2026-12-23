"""An actual DO2 reassertion requires a fresh START and real charge proof."""
import asyncio
import pytest
from test_motor_pulse_release_v37 import coupled
from seer_client import motor_charger_restore as restore


def small_budget(monkeypatch):
    monkeypatch.setattr(restore,'RESTORE_WINDOW_S',.12)
    monkeypatch.setattr(restore,'RETRY_INTERVAL_S',.03)


@pytest.mark.asyncio
async def test_do2_reon_forces_start_despite_old_charging_mode_and_start_bit(monkeypatch):
    import seer_client.charger_app_manual as app
    c,w,actual,charger=coupled(monkeypatch);c._charging=True
    read=charger.read
    def stale(*a,**kw):
        result=read(*a,**kw)
        result['response_json']['status'].update(charging_mode='CHARGING',equipment_status='RUNNING')
        result['response_json']['init_status']={'start_charging':True,'stop_charging':False}
        return result
    monkeypatch.setattr(app,'read_charger_app_status',stale)
    request=w.request
    async def off_on_reset(api,body,**kw):
        response=await request(api,body,**kw)
        if int(api)==6004 and body['status']:actual[2]=False;charger.current=0
        return response
    w.request=off_on_reset
    c.motor_recovery.observe();await c.motor_recovery.task
    assert actual[2] is True and charger.calls==['start_charge'] and charger.current==2
    assert c._motor_recovery_status['charger_state_verified'] is True
    assert c._motor_recovery_status['charger_start_recovery']['start_requests']==1


@pytest.mark.asyncio
async def test_do2_went_off_even_if_charger_still_claims_active_new_start_is_sent(monkeypatch):
    c,w,actual,charger=coupled(monkeypatch)
    request=w.request
    async def off(api,body,**kw):
        response=await request(api,body,**kw)
        if int(api)==6004 and body['status']:actual[2]=False
        return response
    w.request=off
    c.motor_recovery.observe();await c.motor_recovery.task
    assert actual[2] is True and charger.calls==['start_charge']
    assert c._motor_recovery_status['charger_start_recovery']['stage']=='CHARGING_VERIFIED'


@pytest.mark.asyncio
async def test_failed_start_is_not_reported_as_verified_and_later_watchdog_retries(monkeypatch):
    import seer_client.charger_app_manual as app
    from seer_client.motor_charge_watch import tick
    c,w,actual,charger=coupled(monkeypatch);small_budget(monkeypatch)
    request=w.request
    async def drop(api,body,**kw):
        response=await request(api,body,**kw)
        if int(api)==6004 and body['status']:actual[2]=False;charger.current=0;c._charging=False
        return response
    w.request=drop
    def reject(ip,action,**kw):return {'acknowledged':False,'ret_code':7,'message':'fake charger refusal'}
    monkeypatch.setattr(app,'send_charger_control',reject)
    c.motor_recovery.observe();await c.motor_recovery.task
    s=c._motor_recovery_status
    assert s['state']=='RECOVERED' and s['charger_state_verified'] is False
    assert s['charge_maintenance']['state']=='WAITING' and actual[2] is True
    assert c._dock_motor_charger_hold['state']=='UNCONFIRMED'
    monkeypatch.setattr(app,'send_charger_control',charger.send)
    c.motor_recovery._charge_watch_at=-float('inf')
    await tick(c.motor_recovery)
    assert charger.calls==['start_charge'] and charger.current==2
    assert c._motor_recovery_status['charge_maintenance']['state']=='VERIFIED'


@pytest.mark.asyncio
async def test_guardian_reads_charger_even_if_amr_charging_cache_stays_true(monkeypatch):
    from seer_client.motor_charge_watch import tick
    c,w,actual,charger=coupled(monkeypatch);c._charging=True
    c.motor_recovery.observe();await c.motor_recovery.task
    charger.current=0
    await tick(c.motor_recovery)
    assert charger.calls==['start_charge'] and charger.current==2


@pytest.mark.asyncio
async def test_actual_previous_charging_repairs_missing_old_start_tracking(monkeypatch):
    c,w,actual,charger=coupled(monkeypatch);c._charging=True
    c._dock_motor_charger_hold['charger_start_requested']=False
    request=w.request
    async def drop(api,body,**kw):
        response=await request(api,body,**kw)
        if int(api)==6004 and body['status']:actual[2]=False;charger.current=0;c._charging=False
        return response
    w.request=drop
    c.motor_recovery.observe();await c.motor_recovery.task
    assert charger.calls==['start_charge'] and charger.current==2


@pytest.mark.asyncio
async def test_start_ack_and_mode_alone_do_not_prove_current_flow(monkeypatch):
    import seer_client.charger_app_manual as app
    c,w,actual,charger=coupled(monkeypatch);small_budget(monkeypatch);c._charging=True
    request=w.request
    async def drop(api,body,**kw):
        response=await request(api,body,**kw)
        if int(api)==6004 and body['status']:actual[2]=False;charger.current=0
        return response
    w.request=drop
    calls=[]
    def accept_no_output(ip,action,**kw):calls.append(action);return {'acknowledged':True,'ret_code':0}
    monkeypatch.setattr(app,'send_charger_control',accept_no_output)
    c.motor_recovery.observe();await c.motor_recovery.task
    assert 'start_charge' in calls and actual[2] is True and charger.current==0
    assert c._motor_recovery_status['charger_state_verified'] is False
    assert c._motor_recovery_status['charge_maintenance']['state']=='WAITING'
