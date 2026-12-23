"""Mode-3 IMU contact steering and passive camera monitor regressions."""
import math
from pathlib import Path
from types import SimpleNamespace
import pytest

from seer_client.client import SeerClient
from seer_client.marker_creep import propose


class Control:
    def __init__(self):
        self.sent=[]
    async def drive_native(self, **kwargs):
        self.sent.append(kwargs)


class FakeImuVehicle:
    def __init__(self, yaw):
        self._emergency = False
        self._blocked = False
        self.control=Control()
        self.yaw=yaw
    async def read_imu_heading_rad(self):
        if self.yaw is None:
            raise RuntimeError('IMU not available')
        return self.yaw


@pytest.mark.asyncio
@pytest.mark.parametrize('yaw,expected_sign', [(math.radians(.2), -1), (math.radians(-.2), 1), (0, 0)])
async def test_contact_imu_feedback_corrects_heading(yaw, expected_sign):
    v=FakeImuVehicle(yaw)
    out=await SeerClient.move_straight_imu_mm(v,.5,.02,reference_yaw_rad=0.0)
    first=v.control.sent[0]
    assert first['vx_mps']==pytest.approx(.02)
    assert first['w_rad_s']*expected_sign>=0
    if expected_sign:
        assert first['w_rad_s']*expected_sign>0
    assert abs(first['w_rad_s']) <= math.radians(.5)
    assert v.control.sent[-1]['vx_mps']==0
    assert out['imu_heading_error_deg']==pytest.approx(math.degrees(yaw))


@pytest.mark.asyncio
async def test_contact_imu_failure_stops_before_forward():
    v=FakeImuVehicle(None)
    with pytest.raises(RuntimeError, match='IMU not available'):
        await SeerClient.move_straight_imu_mm(v,.5,.02,reference_yaw_rad=0.0)
    assert not v.control.sent


@pytest.mark.asyncio
async def test_contact_large_heading_deviation_blocks_motion():
    v=FakeImuVehicle(math.radians(2.1))
    with pytest.raises(RuntimeError, match='CONTACT_PUSH_IMU_DEVIATION'):
        await SeerClient.move_straight_imu_mm(v,.5,.02,reference_yaw_rad=0.0)
    assert not v.control.sent


def test_mode3_observation_is_separate_from_live_dock():
    path=Path(__file__).resolve().parents[1]/'src'/'seer_client'
    d=(path/'docking_action.py').read_text()
    b=(path/'bridge.py').read_text()
    w=(path/'webui.py').read_text()
    assert 'postdock_monitor: bool = False' in d
    assert 'if live and dock_mode == "marker":' in d
    assert 'camera_docking_completed": bool(postdock_monitor)' in d
    assert 'on_camera_aligned=start_postdock_camera_monitor' in b
    assert 'seerCameraPostDockMonitor' in b
    assert 'd.camera_docking_completed||mode3CameraPassLatched' in w


def test_mode3_uses_original_marker_approach_without_early_alignment():
    # Verify Mode 3 does not inject the cancelled early-alignment parameter.
    source = (Path(__file__).resolve().parents[1] / 'src' / 'seer_client' /
              'docking_action.py').read_text()
    assert 'early_alignment=' not in source
    target = {'x_m': 0, 'z_m': .30, 'yaw_deg': 0}
    measured = {'x_m': .008, 'z_m': .70, 'yaw_deg': 3.0}
    standard = propose(target, measured)
    assert standard.reason == 'FORWARD_CREEP'
    assert standard.v_mps == .025  # original moderate-error slow-down, not early cap
