"""Editable dock_charge branch behavior and charging output validation."""
from __future__ import annotations

import asyncio
import json
from types import SimpleNamespace

import pytest

from seer_client.dock_charge import DockChargeError, _landmark_arrival, run_dock_charge
from seer_client.recipe_builder import BLOCK_SPECS, build_recipe_hcl, managed_recipe_definition


class Robot:
    def __init__(self, station='LM1'):
        self._station=station
        self._location_known=True
        self._x=1.0
        self._y=2.0
        self._th=0.0
        self._map_nodes={'LM1':(1.0,2.0,0.0),'LM3':(5.0,2.0,0.0)}
        self._charging=False
        self._emergency=False
        self._blocked=False
        self._dock_charge_in_progress=False
        self.auto_charge=None
        self.navigation=SimpleNamespace(goto_station=self.goto)
        self.io=SimpleNamespace(set_do=self.set_do)
        self.gotos=[]
        self.outputs=[]
    def position_to_native(self,v):return v
    def angle_to_native(self,v):return v
    async def goto(self,name):self.gotos.append(name)
    async def wait_navigation_terminal(self,*,expected_station,cancel_on_timeout):
        self._station=expected_station
        self._x,self._y,self._th=self._map_nodes[expected_station]
        return {'target_id':expected_station,'task_status':4}
    async def set_do(self,i,on):
        self.outputs.append((i,on))
        if i==2 and on:self._charging=True
    async def cancel_navigation(self):pass


async def good_camera(robot, **opts):
    assert opts['live'] is True
    assert opts['dock_mode'] in ('marker','classic')
    assert robot.outputs[-1] == (2, True)
    return SimpleNamespace(success=True, phase='DOCKED', message='aligned')


@pytest.mark.asyncio
async def test_at_landmark_skips_navigation_and_waits_for_charging():
    r=Robot('LM1')
    result=await run_dock_charge(r,dock_runner=good_camera, arrival_check_mode='station')
    assert r.gotos==[]
    assert r.outputs==[(2,False),(2,True)]
    assert r._dock_charge_status['state']=='success'
    assert r._dock_charge_status['branch']=='DOCK'
    assert 'charging=true' in result


@pytest.mark.asyncio
async def test_elsewhere_moves_configured_landmark_then_docks():
    r=Robot('LM3')
    await run_dock_charge(r,landmark='LM1',dock_runner=good_camera,
                          arrival_check_mode='station',if_elsewhere='navigate')
    assert r.gotos==['LM1']
    assert r._dock_charge_status['branch']=='NAVIGATE'
    assert r._dock_charge_status['current_station']=='LM1'


@pytest.mark.asyncio
async def test_block_can_prevent_auto_navigation_and_output():
    r=Robot('LM3')
    with pytest.raises(DockChargeError,match='NOT_AT_LANDMARK'):
        await run_dock_charge(r,landmark='LM1',dock_runner=good_camera,if_elsewhere='fail')
    assert not r.gotos
    assert (2,True) not in r.outputs
    assert r._dock_charge_status['error_code']=='NOT_AT_LANDMARK'


@pytest.mark.asyncio
async def test_block_can_force_renavigation_even_at_landmark():
    r=Robot('LM1')
    await run_dock_charge(r,landmark='LM1',dock_runner=good_camera,if_at_landmark='navigate')
    assert r.gotos==['LM1']


def test_pose_check_uses_map_and_localization_not_only_station_label():
    r=Robot('LM3')
    matched,source,error=_landmark_arrival(r,'LM1','pose',75,5)
    assert matched and source=='roboshop_map_pose' and error==(0.0,0.0)
    r._x=1.2
    assert _landmark_arrival(r,'LM1','pose',75,5)[0] is False
    assert _landmark_arrival(r,'LM1','station',75,5)[0] is False
    r._location_known=False
    with pytest.raises(DockChargeError,match='LANDMARK_POSE_UNAVAILABLE'):
        _landmark_arrival(r,'LM1','pose',75,5)


def test_block_fields_are_editable_and_roundtrip():
    block=next(s for s in BLOCK_SPECS if s.kind=='dock_charge')
    fields={x.name for x in block.fields}
    required={'landmark','arrival_check_mode','arrival_tolerance_mm','arrival_angle_deg',
              'if_at_landmark','if_elsewhere','dock_mode','charge_do','charging_timeout_s',
              'post_charge_push_distance_mm'}
    assert required <= fields
    data={"name":"userCharge","label":"Charge","blocks":[{
        "kind":"dock_charge", "values":{
            "landmark":"LM3", "arrival_check_mode":"station_and_pose", "arrival_tolerance_mm":40,
            "arrival_angle_deg":3, "if_at_landmark":"dock", "if_elsewhere":"navigate",
            "dock_mode":"marker", "charge_do":2,"charging_timeout_s":28,
            "post_charge_push_distance_mm":1.2,
        },"variables":{}}]}
    hcl,normalized=build_recipe_hcl(json.dumps(data,ensure_ascii=False))
    assert 'seerDockCharge' in hcl
    saved=managed_recipe_definition(hcl, 'userCharge')
    assert saved['blocks'][0]['values']['landmark']=='LM3'
    assert saved['blocks'][0]['values']['arrival_check_mode']=='station_and_pose'
    assert float(saved['blocks'][0]['values']['charging_timeout_s'])==28
    assert float(saved['blocks'][0]['values']['post_charge_push_distance_mm'])==1.2
    assert 'if_elsewhere' in hcl


@pytest.mark.asyncio
async def test_failure_after_camera_does_not_report_success():
    r=Robot()
    async def bad_camera(_r,**kw):
        return SimpleNamespace(success=False,phase='NO_MARKER',message='lost target')
    with pytest.raises(DockChargeError,match='NO_MARKER'):
        await run_dock_charge(r,dock_runner=bad_camera)
    assert r.outputs==[(2,False),(2,True),(2,False)]
    assert r._dock_charge_status['error_code']=='CAMERA_DOCK_FAILED'


@pytest.mark.asyncio
async def test_do5_cannot_be_used_as_charge_relay():
    r=Robot()
    with pytest.raises(DockChargeError,match='docked indicator'):
        await run_dock_charge(r,charge_do=5,dock_runner=good_camera)
    assert not r.outputs

@pytest.mark.asyncio
async def test_manual_dock_charge_do5_uses_mapped_cp_without_charging():
    from seer_client.auto_charge import AutoChargeConfig, SeerAutoChargeService
    r=Robot('LM1')
    r._map_nodes['CP1']=(1.0,2.0,0.0)
    r._task_status=4
    r._location_known=True
    r._speed=0.0
    r._w=0.0
    r.robot_ip='127.0.0.1'
    r.is_connected=lambda: True
    cfg=AutoChargeConfig(enabled=False, mode='classic',charge_cp='CP1',low_soc=30,high_soc=80,
                         dock_confirm_count=3)
    service=SeerAutoChargeService(r,cfg)
    r.auto_charge=service
    service._manual_dock_charge_signal_armed=True
    r._dock_charge_camera_aligned=True
    for i in range(3):
        await service.tick()
    assert service.dock_latched
    assert (5,True) in r.outputs
    r._x=1.1
    await service.tick()
    await service.tick()
    assert (5,False) in r.outputs


def test_cp_map_pose_telemetry_and_webui_tolerances(tmp_path):
    from seer_client.auto_charge import AutoChargeConfig, SeerAutoChargeService
    from seer_client.status import write_controller_status_cache
    from pathlib import Path
    r=Robot()
    r._map_nodes['CP1']=(1.003,2.004,0.0)
    r._location_known=True
    r._task_status=4
    r.auto_charge=SeerAutoChargeService(r,AutoChargeConfig(enabled=False,charge_cp='CP1',
                                                dock_position_tolerance_mm=3.0,dock_angle_tolerance_deg=0.3,
                                                dock_release_position_tolerance_mm=15.0,
                                                dock_release_angle_tolerance_deg=1.0))
    out=tmp_path/'status.json'
    write_controller_status_cache(out,r)
    data=json.loads(out.read_text(encoding='utf-8'))
    detail=data['auto_charge_cp_pose_detail']
    assert detail['available']
    assert detail['delta_x_mm']==-3
    assert detail['delta_y_mm']==-4
    assert detail['distance_mm']==5
    assert detail['entry_mm']==3.0 and detail['release_mm']==15.0
    assert 'ΔX=' in data['auto_charge_dock_pose_text']
    webui_src=(__import__('pathlib').Path(__file__).parents[1]/'src/seer_client/webui.py').read_text(encoding='utf-8')
    for field in ('dock_position_tolerance_mm','dock_angle_tolerance_deg',
                  'dock_release_position_tolerance_mm','dock_release_angle_tolerance_deg',
                  'data-ac-dock-pose'):
        assert field in webui_src
