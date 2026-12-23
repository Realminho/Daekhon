"""Focused v43 Low-SOC review. All chargers, IO, SQL and motion are fake."""
import asyncio,json,sys,time
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'seer_client/tests'))
import pytest
from test_cp_auto_charge_policy import setup,Charger
from test_sql_live_row_v40 import case
from mode3_test_helpers import stub_mode3_charger,legacy_distance_dock
from test_marker_mode_folder_isolation import Vehicle
from seer_client.auto_charge import AutoChargeConfig,SeerAutoChargeService
from seer_client.status import SeerStatusService

DONE='dock_charge 완료: charging=true 확인, DO2 ON'
EVIDENCE={}

def build(monkeypatch,point='LM6',soc=80.,enabled=True):
    c,s,charger=setup(monkeypatch,enabled=enabled)
    s.config=replace(s.config,charge_cp='LM1',dock_charge_landmark='LM6',low_soc=86.,high_soc=88.)
    c._battery=soc;c._battery_last_accepted_at=time.monotonic()
    c._station='WRONG_CONTROLLER_STATION';c._vda_node=point
    c._map_nodes={'LM1':(1.,2.,0.),'LM6':(.7,2.,0.),'LM5':(-2.,2.,0.),'LM4':(-3.,2.,0.)}
    c._x,c._y,c._th=c._map_nodes[point]
    c._vx=c._vy=c._speed=c._w=0.
    return c,s,charger

@pytest.fixture(autouse=True)
def write_evidence():
    yield
    (ROOT.parent/'v44-low-soc-evidence.json').write_text(json.dumps(EVIDENCE,ensure_ascii=False,indent=2),encoding='utf-8')

@pytest.mark.asyncio
@pytest.mark.parametrize('point',['LM1','LM6','LM5'])
@pytest.mark.parametrize('soc',[80.,85.9,86.,86.1,88.])
@pytest.mark.parametrize('enabled',[True,False])
async def test_boundary_matrix(monkeypatch,point,soc,enabled):
    c,s,charger=build(monkeypatch,point,soc,enabled)
    dock=AsyncMock(return_value=DONE)
    monkeypatch.setattr('seer_client.dock_charge.run_dock_charge',dock)
    await s.tick()
    if s._dock_charge_task:await s._dock_charge_task
    expected=enabled and soc<=86.
    assert bool(s._cp_charge_started if point=='LM1' else dock.await_count)==expected
    if not expected:assert 'start_charge' not in charger.calls
    EVIDENCE[f'matrix/{point}/{soc}/{enabled}']=dict(cp_started=s._cp_charge_started,
        dock_calls=dock.await_count,commands=charger.calls,decision=s.decision_reason)


@pytest.mark.asyncio
@pytest.mark.parametrize('point',['LM6','LM5'])
@pytest.mark.parametrize('ack_mode',['complete_stays','move_only_cleared'])
async def test_sql_finished_move_releases_for_low_soc_without_host_ack(monkeypatch,tmp_path,point,ack_mode):
    c,s,charger=build(monkeypatch,point)
    dock=AsyncMock(return_value=DONE)
    monkeypatch.setattr('seer_client.dock_charge.run_dock_charge',dock)
    b,cfg,state,row,cursor=case(tmp_path,lambda key:(True,'ok','unused'))
    b._command_sender=lambda *a:(True,'sent','previous-sql-order')
    b._departure_sender=lambda *a:(True,'prepared')
    release=[];b._release_sender=lambda *a:(release.append('release') or True,'released')
    state['current_position']='LM4';row.update(amr_move=True,amr_targetP=point)
    await s.prepare_external_departure(reason='Daekhon SQL move')
    b._handle_command(cursor,cfg,state,row)
    state.update(current_position=point,order_id='previous-sql-order',target_id=point,task_status=4)
    b._handle_command(cursor,cfg,state,row);b._handle_command(cursor,cfg,state,row)
    assert row['amr_move_complete'] is True and b._active is None
    if ack_mode=='move_only_cleared':row['amr_move']=False
    assert not release and b._release_after_commit_reason
    b._flush_release_after_commit(cfg)
    assert release==['release']
    from seer_client.sql_move_handoff import release as release_idle
    await release_idle(c,reason='arrival committed; ACK independent')
    before=row.copy()
    await s.tick()
    assert s._dock_charge_task is not None
    await s._dock_charge_task
    dock.assert_awaited_once()
    assert row==before and row['amr_move_complete'] is True
    EVIDENCE[f'sql-hold/{point}/{ack_mode}']=dict(row=row,hold=s.external_departure_override,
        dock_calls=dock.await_count,landmark=dock.call_args.kwargs['landmark'],decision=s.decision_reason)



@pytest.mark.asyncio
@pytest.mark.parametrize('point,expected_nav',[('LM6',[]),('LM5',['LM6'])])
async def test_actual_routing_with_connected_neutral_sql_then_camera(monkeypatch,tmp_path,stub_mode3_charger,point,expected_nav):
    import seer_client.dock_charge as docking
    import seer_client.charger_app_manual as app
    import seer_client.webui as web
    vehicle=Vehicle();vehicle.robot_ip='192.0.2.40';vehicle.is_connected=lambda:True
    vehicle._station='WRONG_CONTROLLER';vehicle._vda_node=point
    vehicle._battery_known=True;vehicle._battery=80.;vehicle._task_status=4
    charger=Charger(manual=True)
    for module in (app,web):
        monkeypatch.setattr(module,'send_charger_control',charger.send)
        monkeypatch.setattr(module,'read_charger_app_status',charger.read)
    monkeypatch.setattr(web.time,'sleep',lambda _:None)
    nav=[];camera=[];events=[]
    async def goto(name):
        assert not charger.manual
        nav.append(name);events.append('navigate:'+name);vehicle._vda_node=name
    async def runner(v,**opts):
        assert v._vda_node=='LM6'
        events.append('camera');camera.append((opts['dock_mode'],opts['marker_target_mode']))
        return SimpleNamespace(success=True)
    vehicle.navigation.goto_station=goto
    vehicle.wait_navigation_terminal=AsyncMock(return_value={'target_id':'LM6','task_status':4})
    original=legacy_distance_dock(docking.run_dock_charge)
    async def run(v,**opts):
        # The arrival/camera routing is the real implementation. Contact motion
        # uses its existing fake legacy-distance fixture; no hardware is used.
        opts['post_charge_target_dz_mm']=None
        return await original(v,dock_runner=runner,**opts)
    monkeypatch.setattr(docking,'run_dock_charge',run)
    snapshot=tmp_path/'sql-snapshot.json'
    snapshot.write_text(json.dumps(dict(sampled_at=time.time(),robot_ip=vehicle.robot_ip,connected=True,
        online=True,amr_docking=False,amr_currentP=point,poll_interval_sec=.25)),encoding='utf-8')
    s=SeerAutoChargeService(vehicle,AutoChargeConfig(enabled=True,mode='dock_charge',charge_cp='LM1',
        dock_charge_landmark='LM6',low_soc=86.,high_soc=88.,charger_ip='192.0.2.41',sql_dock_snapshot_path=str(snapshot)))
    vehicle.auto_charge=s
    await s.tick();assert s._dock_charge_task
    await s._dock_charge_task
    assert nav==expected_nav and camera==[('marker','marker_charge_creep')]
    assert s._dock_charge_verified
    EVIDENCE[f'actual-routing/{point}']=dict(soc=80,low=86,high=88,sql_connected=True,
        commands=charger.calls,navigation=nav,camera_modes=camera,events=events,verified=s._dock_charge_verified)


@pytest.mark.asyncio
@pytest.mark.parametrize('point',['LM1','LM6'])
async def test_stale_soc_cannot_authorize_new_charge(monkeypatch,point):
    c,s,charger=build(monkeypatch,point)
    c._battery_last_accepted_at=time.monotonic()-3600.
    SeerStatusService(c)._apply_battery({'battery_level':'unavailable','charging':False})
    assert c._battery_known and c._battery==80.
    dock=AsyncMock(return_value=DONE);monkeypatch.setattr('seer_client.dock_charge.run_dock_charge',dock)
    await s.tick()
    if s._dock_charge_task:await s._dock_charge_task
    started=s._cp_charge_started if point=='LM1' else bool(dock.await_count)
    assert not started
    EVIDENCE[f'additional/stale-soc/{point}']=dict(age_s=time.monotonic()-c._battery_last_accepted_at,
        soc=c._battery,known=c._battery_known,started=started,decision=s.decision_reason)


@pytest.mark.asyncio
async def test_verified_camera_charge_repairs_unexpected_do2_off(monkeypatch):
    c,s,charger=build(monkeypatch,'LM1')
    await c.io.set_do(2,True);s._charge_do_state=True
    s._auto_cycle_active=s._dock_charge_verified=True
    s._dock_reference_pose_native=(c._x,c._y,c._th)
    s._camera_completed_pose_native=s._dock_reference_pose_native
    c._charging=True;await s.tick()
    # A controller output drop, not an operator stop or a departure request.
    for output in c.io.cache.latest['DO']:
        if output['id']==2:output['status']=False
    c._charging=False
    s._charge_keep_at=0.
    before=len(c.io.calls)
    for _ in range(5):await s.tick()
    writes=c.io.calls[before:]
    assert s._actual_do_state(2) is True and (2,True) in writes
    assert s._dock_charge_verified
    EVIDENCE['additional/do2-cache']=dict(actual_do2=s._actual_do_state(2),cached_do2=s._charge_do_state,
        repair_commands=writes,charging=c._charging,decision=s.decision_reason)


@pytest.mark.asyncio
async def test_accepted_dock_keeps_navigation_when_soc_recovers_above_low_during_preflight(monkeypatch):
    c,s,charger=build(monkeypatch,'LM5')
    events=[]
    async def ready():c._battery=87.;events.append('soc:87-before-navigation')
    async def dock(v,**opts):
        events.append('navigation:'+opts['landmark'])
        await c.navigation.goto_station(opts['landmark'])
        return DONE
    monkeypatch.setattr(s,'_ensure_charger_automatic',ready)
    monkeypatch.setattr('seer_client.dock_charge.run_dock_charge',dock)
    await s.tick();await s._dock_charge_task
    assert c.navigation.calls==['LM6'] and c._battery==87.
    EVIDENCE['additional/soc-preflight-change']=dict(events=events,soc_at_navigation=87.,low=86.,high=88.)
