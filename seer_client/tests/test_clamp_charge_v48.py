"""Pneumatic clamping is feedback; departures require command evidence."""
import asyncio
import math
from dataclasses import replace
from types import MethodType,SimpleNamespace
from unittest.mock import AsyncMock
import pytest
from test_cp_auto_charge_policy import setup
from test_charger_alarm_departure_only import prime_charging
from seer_client.status import SeerStatusService


def completed(monkeypatch,*,enabled=True):
    c,s,pile=setup(monkeypatch,enabled=enabled,manual=True,current=2)
    s.config=replace(s.config,charge_cp='LM1',dock_charge_landmark='LM6',low_soc=70.,high_soc=91.)
    c._vda_node=c._station='LM1';c._map_nodes['LM1']=(1.,2.,0.)
    c.position_from_native=c.angle_from_native=float
    c._battery=79.;prime_charging(c,s);s.confirm_camera_charge()
    c._dock_soc_policy=dict(active=False,completed=True,maintain=True)
    return c,s,pile


@pytest.mark.asyncio
@pytest.mark.parametrize('enabled',[True,False])
@pytest.mark.parametrize('axis,value',[('_vx',.03),('_vy',-.02),('_w',.1),('_speed',.03)])
async def test_completed_lm1_soc79_clamp_motion_keeps_do2_charger_and_do5(monkeypatch,enabled,axis,value):
    c,s,pile=completed(monkeypatch,enabled=enabled)
    c._x+=.0015;c._th+=math.radians(.057);setattr(c,axis,value)
    status=SeerStatusService(c)
    for _ in range(5):
        # Actual feedback can move; the received motion request stays zero.
        status._apply_speed(dict(r_vx=0.,r_vy=0.,r_w=0.))
        await s.tick()
    assert s._dock_charge_verified and s._dock_signal_state is True
    assert (2,False) not in c.io.calls and (5,False) not in c.io.calls
    assert pile.current==2 and pile.calls==[] and not s.last_charge_off
    assert '출발 명령' in s.decision_reason


@pytest.mark.asyncio
async def test_missing_vda_and_passive_pose_changes_never_invent_a_departure_command(monkeypatch):
    c,s,pile=completed(monkeypatch);c._vda_position_provider=lambda:None
    c._vx=.01;c._charging=False
    for _ in range(4):await s.tick()
    assert s._dock_charge_verified and (2,False) not in c.io.calls and pile.calls==[]


@pytest.mark.asyncio
@pytest.mark.parametrize('lost',['do2','charger','both'])
async def test_existing_verified_charge_repairs_lost_output_after_clamp_settles(monkeypatch,lost):
    c,s,pile=completed(monkeypatch);c._vx=.02;c._w=.04;c._charging=False
    if lost in ('do2','both'):
        next(x for x in c.io.cache.latest['DO'] if x['id']==2)['status']=False
    if lost in ('charger','both'):pile.current=0
    await s.tick()
    assert (2,True) not in c.io.calls and (2,False) not in c.io.calls
    assert not pile.calls and s._dock_charge_verified and s._actual_do_state(5) is True
    assert '정지 미확인' in s._charge_keep_status
    c._vx=c._w=0.
    s._charge_keep_at=0.
    await s.tick()
    assert s._actual_do_state(2) is True and pile.current==2 and pile.manual
    assert 'stop_charge' not in pile.calls and 'automatic_mode' not in pile.calls
    # A restored DO2 with actual AMR charging=false needs START as well.
    assert pile.calls==['start_charge']
    assert s._dock_charge_verified


@pytest.mark.asyncio
@pytest.mark.parametrize('feedback', ['actual_speed', 'controller_task', 'vda_driving', 'received_motion', 'away_pose'])
async def test_prior_dock_cannot_rearm_do2_with_unrecognized_departure(monkeypatch, feedback):
    c, s, pile = completed(monkeypatch, enabled=False)
    # Simulate the controller leaving DO2 OFF after a docked session, without a departure latch.
    await c.io.set_do(2, False)
    c.io.calls.clear()
    c._charging = False
    pile.current = 0.
    if feedback == 'actual_speed':
        c._speed = .12
    elif feedback == 'controller_task':
        c._task_status = 2
    elif feedback == 'vda_driving':
        provider = c._vda_position_provider
        c._vda_position_provider = lambda: dict(provider(), driving=True)
    elif feedback == 'received_motion':
        SeerStatusService(c)._apply_speed(dict(r_vx=.001, r_vy=0., r_w=0.))
    else:
        c._x += .3  # Even a stale VDA LM1 label cannot authorize rearming outside the dock.
    await s.tick()
    assert not s._charger_cp_departure_requested
    assert (2, True) not in c.io.calls
    assert pile.calls == []
    assert 'DO2 ON/충전 START 보류' in s._charge_keep_status


@pytest.mark.asyncio
@pytest.mark.parametrize('transition', ['departure', 'high_soc', 'new_dock', 'already_contacting'])
async def test_pending_do2_request_rechecks_ownership_before_api6001(monkeypatch, transition):
    from seer_client.client import SeerClient
    from seer_client.commands import COMMAND_CATALOG

    c, manager, _ = completed(monkeypatch)
    c.validate_command_params = MethodType(SeerClient.validate_command_params, c)
    c.command_timeout = .2
    sent = []
    c._dock_charge_in_progress = transition == 'already_contacting'

    async def request(api, body, *, before_send, **kwargs):
        if transition == 'departure':
            manager.note_navigation_departure('LM6', source='test-in-flight')
            manager._dock_charge_verified = False
        elif transition == 'high_soc':
            c._battery = c.auto_charge.config.high_soc
        elif transition == 'new_dock':
            c._dock_charge_in_progress = True
        decision = before_send()
        if decision is None:
            sent.append((int(api), body))
            return {'ret_code': 0}
        return decision

    c._ports = {COMMAND_CATALOG['set_do'].port: SimpleNamespace(request=request)}
    result = await SeerClient.send_command(c, 'set_do', id=2, status=True)
    if transition == 'already_contacting':
        assert sent == [(6001, {'id': 2, 'status': True})]
    else:
        assert sent == []
        assert result['reason'] == 'POST_DOCK_DO2_ON_HELD'


@pytest.mark.asyncio
async def test_clamp_feedback_arriving_during_start_ack_cannot_trigger_keeper_cleanup_stop(monkeypatch):
    import seer_client.charger_app_manual as app
    c,s,pile=completed(monkeypatch);pile.current=0;wire=pile.send
    def start(ip,action,**kw):
        result=wire(ip,action,**kw)
        if action=='start_charge':c._vx=.03;c._w=.06;c._x+=.0015
        return result
    monkeypatch.setattr(app,'send_charger_control',start)
    await s.tick()
    assert pile.calls==['start_charge'] and pile.current==2 and s._dock_charge_verified
    assert (2,False) not in c.io.calls


@pytest.mark.asyncio
async def test_real_departure_during_start_ack_drains_start_and_stops_it(monkeypatch):
    import seer_client.charger_app_manual as app
    c,s,pile=completed(monkeypatch);pile.current=0;wire=pile.send
    def start(ip,action,**kw):
        result=wire(ip,action,**kw)
        if action=='start_charge':s.note_navigation_departure('LM6',source='test-new-command')
        return result
    monkeypatch.setattr(app,'send_charger_control',start)
    await s.tick()
    assert pile.calls==['start_charge','stop_charge'] and pile.current==0
    assert s._charger_cp_departure_requested
    await s.tick()
    assert pile.calls.count('start_charge')==1 and pile.calls[-1]=='automatic_mode'


@pytest.mark.asyncio
@pytest.mark.parametrize('high',[91.,96.])
async def test_high_soc_still_stops_charging_during_clamp_without_releasing_dock_signal(monkeypatch,high):
    c,s,pile=completed(monkeypatch);c._vx=.02;c._battery=high
    await s.tick()
    assert s._actual_do_state(2) is False and pile.current==0 and 'stop_charge' in pile.calls
    assert s._actual_do_state(5) is True and s.last_charge_off['reason']=='HIGH_SOC'
    for _ in range(3):await s.tick()
    assert 'start_charge' not in pile.calls


@pytest.mark.asyncio
@pytest.mark.parametrize('axis,requested',[('r_vx',.005),('r_vx',-.005),('r_vy',.004),('r_w',.01)])
async def test_api1005_received_command_edge_identifies_remote_jog_not_external_force(monkeypatch,axis,requested):
    c,s,pile=completed(monkeypatch);status=SeerStatusService(c)
    status._apply_speed(dict(vx=.02,vy=0.,w=.02,r_vx=0.,r_vy=0.,r_w=0.))
    assert not s._charger_cp_departure_requested
    received=dict(r_vx=0.,r_vy=0.,r_w=0.);received[axis]=requested
    status._apply_speed(received)
    assert s._charger_cp_departure_requested and s._charger_departure_source=='API1005_RECEIVED_COMMAND'
    c._vx=c._vy=c._w=c._speed=0.
    await s.tick()
    assert pile.calls==['stop_charge','automatic_mode'] and (2,False) in c.io.calls


@pytest.mark.parametrize('payload',[{},dict(vx=.2,vy=.1,w=.1),dict(r_vx=.01),dict(r_vx=math.nan,r_vy=0.,r_w=0.),dict(r_vx=True,r_vy=0.,r_w=0.)])
def test_missing_or_invalid_received_fields_are_not_command_evidence(monkeypatch,payload):
    c,s,_=completed(monkeypatch);SeerStatusService(c)._apply_speed(payload)
    assert not s._charger_cp_departure_requested


def test_previous_dock_contact_command_is_not_mistaken_for_a_new_remote_jog(monkeypatch):
    c,s,_=completed(monkeypatch);status=SeerStatusService(c)
    status._apply_speed(dict(r_vx=.005,r_vy=0.,r_w=0.))
    assert not s._charger_cp_departure_requested
    c._dock_charge_in_progress=True
    status._apply_speed(dict(r_vx=0.,r_vy=0.,r_w=0.))
    status._apply_speed(dict(r_vx=.005,r_vy=0.,r_w=0.))
    assert not s._charger_cp_departure_requested


@pytest.mark.asyncio
@pytest.mark.parametrize('w',[0.,.01])
async def test_actual_client_native_request_stops_charge_and_verifies_auto_before_motion_wire(monkeypatch,w):
    from seer_client.client import SeerClient
    from seer_client.commands import COMMAND_CATALOG
    c,s,pile=completed(monkeypatch);c.validate_command_params=MethodType(SeerClient.validate_command_params,c)
    c.command_timeout=.2;sent=[]
    async def request(api,body,**kw):
        if kw.get('before_send'):assert kw['before_send']() is None
        assert pile.calls==['stop_charge','automatic_mode'] and pile.current==0 and not pile.manual
        assert s._actual_do_state(2) is False
        sent.append((api,body));return {'ret_code':0}
    c._ports={COMMAND_CATALOG['motion'].port:SimpleNamespace(request=request)}
    await SeerClient.send_command(c,'motion',vx=.005 if not w else 0.,vy=0.,w=w,duration=100)
    assert len(sent)==1 and s._charger_cp_departure_requested


@pytest.mark.asyncio
@pytest.mark.parametrize('in_dock',[True,False])
async def test_own_docking_and_zero_motion_requests_do_not_stop_charge(monkeypatch,in_dock):
    from seer_client.client import SeerClient
    from seer_client.commands import COMMAND_CATALOG
    c,s,pile=completed(monkeypatch);c._dock_charge_in_progress=in_dock
    c.validate_command_params=MethodType(SeerClient.validate_command_params,c);c.command_timeout=.2
    wire=AsyncMock(return_value={'ret_code':0});c._ports={COMMAND_CATALOG['motion'].port:SimpleNamespace(request=wire)}
    await SeerClient.send_command(c,'motion',vx=.005 if in_dock else 0.,vy=0.,w=0.,duration=100)
    assert pile.calls==[] and not s._charger_cp_departure_requested


@pytest.mark.asyncio
async def test_new_charge_cannot_start_from_unconfirmed_moving_cp(monkeypatch):
    c,s,pile=setup(monkeypatch,manual=True,current=0);c._vx=c._speed=.02
    await s.tick()
    assert 'start_charge' not in pile.calls and (2,True) not in c.io.calls


@pytest.mark.asyncio
async def test_passive_clamp_during_motor_charge_restoration_does_not_issue_cleanup_stop(monkeypatch):
    from test_motor_pulse_release_v37 import coupled
    import seer_client.charger_app_manual as app
    c,wire,actual,pile=coupled(monkeypatch)
    c._charging = c._location_known = True
    c.auto_charge.confirm_camera_charge()
    request=wire.request
    async def drop(api,body,**kw):
        result=await request(api,body,**kw)
        if int(api)==6004 and body['status']:actual[2]=False;pile.current=0
        return result
    wire.request=drop
    send=pile.send
    def clamp(ip,action,**kw):
        result=send(ip,action,**kw)
        if action=='start_charge':
            wire.speed=dict(ret_code=0,vx=.02,vy=0.,w=0.)
            c.status_service.apply(1005,wire.speed)
        return result
    monkeypatch.setattr(app,'send_charger_control',clamp)
    c.motor_recovery.observe();await c.motor_recovery.task
    assert 'start_charge' in pile.calls and 'stop_charge' not in pile.calls
    assert actual[2] is True and pile.current==2
