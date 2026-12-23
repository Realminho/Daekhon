"""Native map heading, bounded zero-translation rotation and mode-3 handoff."""
import asyncio
import math
import time
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest
from seer_client import heading_docking as seven
from seer_client.dock_charge import run_dock_charge, DockChargeError


def robot(monkeypatch, heading=0.):
    from test_mode3_manual_charge_v10 import context
    c,manager,charger=context(monkeypatch,manual=True)
    c._map_nodes['ENTRY']=(0.,0.,0.)
    c._station=c._vda_node='ENTRY'
    c._vx=c._vy=c._speed=c._w=0.
    state=SimpleNamespace(deg=heading,w=0.,commands=[],reads=0,x=0.,ack=0,change=True)
    async def send(name,**kw):
        if name=='query_location':
            state.reads+=1
            if state.change:state.deg=seven.wrap_deg(state.deg+math.degrees(state.w)*.3)
            return dict(ret_code=0,x=state.x,y=0.,angle=math.radians(state.deg))
        if name=='stop':state.w=0.
        return dict(ret_code=0)
    async def drive(**kw):
        state.commands.append(kw)
        state.w=kw['w_rad_s']
        return dict(ret_code=state.ack)
    async def speed():c._w=state.w
    c.send_command=send
    c.control=SimpleNamespace(drive_native=drive)
    c.status_service=SimpleNamespace(get_speed=speed,apply=lambda *a:None)
    monkeypatch.setattr(seven,'REFRESH_S',.001)
    return c,manager,charger,state


async def align(c,goal=0.,**kw):
    diag={}
    await seven.align(c,plan=seven.checked(goal),remaining=lambda:10.,guard=lambda:None,
        diagnostics=diag,publish=lambda *a:None,landmark='ENTRY',**kw)
    return diag


@pytest.mark.parametrize('start,goal,sign',[(179.,-179.,1),(-179.,179.,-1),(4.,0.,-1),(-4.,0.,1)])
@pytest.mark.asyncio
async def test_shortest_rotation_degrees_to_native_radians_and_zero_translation(monkeypatch,start,goal,sign):
    c,_,_,s=robot(monkeypatch,start)
    diag=await align(c,goal)
    positive=[p for p in s.commands if p['w_rad_s']]
    assert positive and all(p['w_rad_s']*sign>0 for p in positive)
    assert all(p['vx_mps']==p['vy_mps']==0. and p['duration_ms']<=350 for p in s.commands)
    assert max(abs(p['w_rad_s']) for p in positive)<=math.radians(2.)
    assert abs(seven.wrap_deg(s.deg-goal))<=.3
    assert diag['heading_alignment_verified'] and s.w==0.


@pytest.mark.asyncio
async def test_already_aligned_heading_does_not_rotate_or_use_cached_display_angle(monkeypatch):
    c,_,_,s=robot(monkeypatch,30.1)
    c._th=9999. # Invalid stale display angle must not control rotation.
    diag=await align(c,30.)
    assert not any(p['w_rad_s'] for p in s.commands)
    assert diag['heading_current_deg']==pytest.approx(30.1)


@pytest.mark.parametrize('problem',['reply','position','ack','motor','stop','jump','progress','timeout'])
@pytest.mark.asyncio
async def test_failed_feedback_or_safety_never_completes_and_stops(monkeypatch,problem):
    c,_,_,s=robot(monkeypatch,3.)
    remaining=lambda:10.
    if problem=='reply':c.send_command=AsyncMock(return_value={'ret_code':0})
    if problem=='position':s.x=.2
    if problem=='ack':s.ack=5
    if problem=='motor':c._motor_recovery_hold=True
    if problem=='timeout':remaining=lambda:0.
    if problem=='progress':s.change=False;monkeypatch.setattr(seven,'NO_PROGRESS_S',.01)
    if problem in ('stop','jump'):
        send=c.send_command
        async def mutate(name,**kw):
            if name=='query_location' and s.reads==1:
                if problem=='stop':c._mode3_output_stop_requested=True
                else:s.deg+=45.
            return await send(name,**kw)
        c.send_command=mutate
    def guard():
        if getattr(c,'_mode3_output_stop_requested',False):raise RuntimeError('OPERATOR_STOP')
    diag={}
    with pytest.raises((RuntimeError,TimeoutError)):
        await seven.align(c,plan=seven.checked(0.),remaining=remaining,guard=guard,
            diagnostics=diag,publish=lambda *a:None,landmark='ENTRY')
    assert not diag.get('heading_alignment_verified')
    assert s.w==0.


@pytest.mark.asyncio
async def test_cancel_during_rotation_sends_stop(monkeypatch):
    c,_,_,s=robot(monkeypatch,90.)
    task=asyncio.create_task(align(c))
    while not s.commands:await asyncio.sleep(.001)
    task.cancel()
    with pytest.raises(asyncio.CancelledError):await task
    assert s.w==0.


@pytest.mark.parametrize('value',[None,True,'',math.nan,math.inf,181.,-181.])
def test_invalid_or_unset_heading_never_overwrites_valid_setting(tmp_path,value):
    seven.save_settings(tmp_path,robot_ip='amr',heading_deg=12.)
    before=(tmp_path/seven.FILENAME).read_bytes()
    with pytest.raises(ValueError):seven.save_settings(tmp_path,robot_ip='amr',heading_deg=value)
    assert (tmp_path/seven.FILENAME).read_bytes()==before


def test_settings_are_per_robot_and_unset_fails_closed(tmp_path):
    assert seven.load_settings(tmp_path,robot_ip='amr')['heading_deg'] is None
    with pytest.raises(ValueError,match='NOT_CONFIGURED'):seven.load_settings(tmp_path,robot_ip='amr',required=True)
    seven.save_settings(tmp_path,robot_ip='amr',heading_deg=180.)
    assert seven.load_settings(tmp_path,robot_ip='amr')['heading_deg']==-180.
    with pytest.raises(ValueError,match='MISMATCH'):seven.load_settings(tmp_path,robot_ip='other')


@pytest.mark.asyncio
@pytest.mark.parametrize('elsewhere',[False,True])
async def test_entry_then_actual_heading_then_unchanged_mode3_camera_before_do2(monkeypatch,elsewhere):
    c,manager,charger,s=robot(monkeypatch,3.)
    monkeypatch.setattr(seven,'load_plan',lambda *a:seven.checked(0.))
    if elsewhere:c._x=1.;c._vda_node='FAR'
    async def go(name):
        c._x=0.;c._vda_node=c._station=name
    c.navigation.goto_station=AsyncMock(side_effect=go)
    c.wait_navigation_terminal=AsyncMock(return_value=dict(task_status=4,target_id='ENTRY'))
    async def camera(vehicle,**kw):
        assert kw['marker_target_mode']=='marker_charge_creep'
        assert kw['dock_mode']=='marker' # Existing mode-3 runner uses marker algorithm + its own target.
        assert c._dock_charge_status['heading_alignment_verified']
        assert s.w==0. and abs(s.deg)<=.3
        assert 'start_charge' in charger.calls and (2,True) not in c.io.calls
        raise RuntimeError('TEST_REACHED_UNCHANGED_MODE3')
    with pytest.raises(DockChargeError,match='TEST_REACHED_UNCHANGED_MODE3'):
        await run_dock_charge(c,landmark='ENTRY',camera_only=True,dock_mode=seven.MODE,
            post_charge_target_dz_mm=-19.5,action_id='seven',dock_runner=camera)
    assert c.navigation.goto_station.await_count==int(elsewhere)
    assert c._dock_charge_status['requested_dock_mode']==seven.MODE
    assert not c._mode3_camera_motion_owned and not c._dock_charge_in_progress


@pytest.mark.asyncio
async def test_unset_heading_does_not_touch_camera_charger_or_outputs(monkeypatch):
    c,_,charger,s=robot(monkeypatch)
    def missing(*a):raise ValueError('MODE7_HEADING_NOT_CONFIGURED')
    monkeypatch.setattr(seven,'load_plan',missing)
    camera=AsyncMock()
    with pytest.raises(ValueError,match='NOT_CONFIGURED'):
        await run_dock_charge(c,landmark='ENTRY',dock_mode=seven.MODE,dock_runner=camera)
    assert not c.io.calls and not charger.calls and not s.commands
    camera.assert_not_awaited()


@pytest.mark.asyncio
async def test_final_drift_is_rechecked_and_corrected_before_handoff(monkeypatch):
    c,_,_,s=robot(monkeypatch,0.)
    wire=c.send_command
    async def drift(name,**kw):
        if name=='query_location' and s.reads==3:s.deg=1.
        return await wire(name,**kw)
    c.send_command=drift
    diag=await align(c)
    assert diag['heading_alignment_verified'] and abs(s.deg)<=.3
    assert any(p['w_rad_s']<0 for p in s.commands)


@pytest.mark.asyncio
async def test_motor_recovery_epoch_change_during_reply_cannot_resume_rotation(monkeypatch):
    c,_,_,s=robot(monkeypatch,4.)
    wire=c.send_command
    async def recovered(name,**kw):
        reply=await wire(name,**kw)
        if name=='query_location':c._motor_recovery_epoch=1
        return reply
    c.send_command=recovered
    with pytest.raises(RuntimeError,match='MODE7_HEADING_STOP'):await align(c)
    assert not any(p['w_rad_s'] for p in s.commands)


@pytest.mark.asyncio
async def test_complete_mode7_keeps_mode3_continuous_contact_and_current_charge_policy(monkeypatch):
    from test_camera_dz_charge_push_v14 import (install_native_contact_stream,
        assert_uninterrupted_native_stream,TARGET,publish,refresh_fake_charging_status)
    import seer_client.marker_charge_observer as observer
    c,_,_,s=robot(monkeypatch)
    monkeypatch.setattr(seven,'load_plan',lambda *a:seven.checked(0.))
    optical=SimpleNamespace(dz=-16.,valid=True,positive_count=0)
    commands=install_native_contact_stream(c,optical,speed=.005)
    wire=c.send_command
    async def location(name,**kw):
        if name=='query_location':return dict(ret_code=0,x=0.,y=0.,angle=0.)
        return await wire(name,**kw)
    c.send_command=location
    async def observe(vehicle,**kw):
        observer.begin_mode3_dz_producer(c,action_id=kw['action_id'],producer_id='seven',
            target=TARGET,marker_target_mode='marker_charge_creep')
        while True:
            publish(c,optical,action=kw['action_id']);refresh_fake_charging_status(c)
            await asyncio.sleep(.001)
    actual_start=observer.start_mode3_dz_observer
    monkeypatch.setattr(observer,'start_mode3_dz_observer',lambda vehicle,action_id,**kw:
        actual_start(vehicle,action_id,runner=observe))
    try:
        await run_dock_charge(c,landmark='ENTRY',dock_mode=seven.MODE,
            post_charge_target_dz_mm=-19.5,post_charge_push_speed_mps=.005,
            charging_timeout_s=5.,action_id='seven-full',
            dock_runner=AsyncMock(return_value=SimpleNamespace(success=True)))
        assert c._dock_charge_status['state']=='success' and c._charging
        assert c._dock_charge_status['heading_alignment_verified']
        assert optical.dz<=-19.5
        assert_uninterrupted_native_stream(commands,speed=.005)
    finally:await observer.stop_mode3_dz_observer(c)
