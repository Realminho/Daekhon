"""Charging action and global monitor tests; hardware is not required."""
import asyncio
import importlib.util
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from seer_client.auto_charge import AutoChargeConfig, SeerAutoChargeService
from seer_client.dock_charge import DockChargeError, run_dock_charge

ROOT = Path(__file__).resolve().parents[1] / "src" / "seer_client"

class MockNav:
    def __init__(self, vehicle):
        self.vehicle=vehicle
        self.targets=[]
    async def goto_station(self, dest):
        self.targets.append(dest)
    async def cancel(self):
        self.cancelled=True

class MockIO:
    def __init__(self, robot):
        self.robot = robot
        self.calls=[]
    async def set_do(self,n,on):
        self.calls.append((n,on))
        if n == 2:
            # Mock post-relay battery update; never infer this in production.
            self.robot._charging = bool(on)
            self.robot._charging_status_seq += 1

class MockVehicle:
    def __init__(self, station='LM1'):
        self._station=station
        self._battery_known=True
        self._battery=20
        self._charging=False
        self._emergency=False
        self._blocked=False
        self._task_status=4
        self._vx=0
        self._w=0
        self._dock_charge_in_progress=False
        self._charging_status_seq=0
        self.io=MockIO(self)
        self.navigation=MockNav(self)
        self.auto_charge=None
        self._x=self._y=self._th=0.;self._location_known=True
        self._vda_position_provider=lambda: {
            'last_node_id':self._station,'x':self._x,'y':self._y,'theta':self._th,
            'position_initialized':True,'updated_at_mono':time.monotonic(),'driving':False}
    def position_to_native(self,v):return v
    def angle_to_native(self,v):return v
    async def wait_navigation_terminal(self, **kwargs):
        self._station=kwargs['expected_station']
        return {'task_status':4, 'target_id':self._station}
    def is_connected(self):
        return True

@pytest.mark.asyncio
async def test_direct_lm1_camera_success_do2_before_camera():
    robot=MockVehicle('LM1')
    observed=[]
    async def runner(_r,**kwargs):
        observed.append((kwargs['live'], kwargs['dock_mode']))
        assert robot.io.calls == [(2, False), (2, True)]
        assert robot._dock_charge_status['stage'] == 'CAMERA_DOCKING'
        return SimpleNamespace(success=True)
    result=await run_dock_charge(robot, dock_runner=runner)
    assert 'DO2 ON' in result
    assert robot.navigation.targets==[]
    assert observed==[(True,'marker')]
    assert robot.io.calls==[(2,False),(2,True)]
    assert not robot._dock_charge_in_progress

@pytest.mark.asyncio
async def test_other_station_navigates_before_camera():
    robot=MockVehicle('LM6')
    async def runner(_r,**kwargs):
        assert robot.navigation.targets==['LM1']
        assert robot._station=='LM1'
        assert robot.io.calls == [(2, False), (2, True)]
        return SimpleNamespace(success=True)
    await run_dock_charge(robot,dock_runner=runner)
    assert robot.io.calls[-1]==(2,True)

@pytest.mark.asyncio
async def test_failed_camera_turns_pre_enabled_do2_off():
    robot=MockVehicle('LM1')
    async def runner(_r,**kwargs):
        return SimpleNamespace(success=False,phase='NO_MARKER',message='marker missing')
    with pytest.raises(DockChargeError):
        await run_dock_charge(robot,dock_runner=runner)
    assert robot.io.calls == [(2,False),(2,True),(2,False)]
    assert not robot._dock_charge_in_progress

@pytest.mark.asyncio
async def test_auto_mode_low_soc_camera_only_and_high_soc_off():
    robot=MockVehicle('LM1')
    config=AutoChargeConfig(enabled=True, mode='dock_charge', low_soc=30, high_soc=80)
    service=SeerAutoChargeService(robot,config)
    robot.auto_charge=service
    runs=[]
    async def fake_run():
        runs.append('camera')
        service._dock_charge_verified=True
        await service._set_do(2,True)
    service._auto_dock_charge_sequence=fake_run
    await service.tick()
    await asyncio.sleep(0)
    await service.tick()
    assert robot.navigation.targets == []
    assert runs == ['camera']
    assert (2, True) in robot.io.calls
    robot._battery=85
    await service.tick()
    assert (2, False) in robot.io.calls

@pytest.mark.asyncio
async def test_auto_mode_never_charges_on_camera_failure():
    robot=MockVehicle('LM1')
    cfg=AutoChargeConfig(enabled=True, mode='dock_charge', low_soc=30, high_soc=80)
    svc=SeerAutoChargeService(robot,cfg)
    robot.auto_charge=svc
    async def fail():
        raise DockChargeError('failed optical docking')
    svc._auto_dock_charge_sequence=fail
    await svc.tick()
    await asyncio.sleep(0)
    await svc.tick()
    assert (2,True) not in robot.io.calls
    assert robot.navigation.targets==[]


def test_global_monitor_contains_all_page_status_stream_urls():
    from seer_client.docking_monitor_ui import docking_monitor_html
    html=docking_monitor_html(['seer:one','seer:two'])
    assert '/seer/docking/status.json?' in html
    assert '/seer/docking/stream.mjpg?' in html
    assert "Date.now()-successAt>=5000" in html
    assert "succeeded(d)" in html
    assert "d.status==='failed'" in html
    assert 'seer:one' in html
    src=(ROOT/'webui.py').read_text(encoding='utf-8')
    assert 'docking_monitor_html(_SEER_MAP_VIEWS.keys())' in src
    assert 'assets + _BROWSER_HEARTBEAT_SCRIPT' in src

@pytest.mark.asyncio
async def test_navigation_never_energizes_charge_do_before_camera():
    robot = MockVehicle('LM9')
    observed = []
    async def goto(dest):
        observed.append(('navigate', dest, tuple(robot.io.calls)))
        assert (2, True) not in robot.io.calls
        robot.navigation.targets.append(dest)
    robot.navigation.goto_station = goto
    async def camera(_r, **kwargs):
        observed.append(('camera', kwargs['dock_mode'], tuple(robot.io.calls)))
        assert robot._station == 'LM1'
        assert robot.io.calls[-1] == (2, True)
        return SimpleNamespace(success=True)
    await run_dock_charge(robot, dock_runner=camera)
    assert observed[0][0] == 'navigate' and observed[1][0] == 'camera'


@pytest.mark.asyncio
async def test_cancelled_camera_always_requests_charge_do_off():
    robot = MockVehicle('LM1')
    async def cancelled(_r, **kwargs):
        assert robot.io.calls[-1] == (2, True)
        raise asyncio.CancelledError()
    with pytest.raises(asyncio.CancelledError):
        await run_dock_charge(robot, dock_runner=cancelled)
    assert robot.io.calls[-1] == (2, False)
    assert robot._dock_charge_status['state'] == 'cancelled'


@pytest.mark.asyncio
@pytest.mark.parametrize('enabled', [True, False])
async def test_do5_not_asserted_by_early_charging_before_camera_docked(enabled):
    robot = MockVehicle('LM1')
    cfg = AutoChargeConfig(enabled=enabled, mode='dock_charge')
    service = SeerAutoChargeService(robot, cfg)
    robot.auto_charge = service
    robot._dock_charge_in_progress = True
    robot._dock_charge_camera_aligned = False
    robot._charging = True  # possible as DO2 is enabled before alignment
    service._manual_dock_charge_signal_armed = True
    await service.tick()
    assert (5, True) not in robot.io.calls
