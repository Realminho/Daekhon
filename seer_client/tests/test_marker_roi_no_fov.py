"""Fresh detected marker ROI owns marker docking, without predictive recovery."""
import numpy as np
import pytest

from seer_client.marker_creep import propose
from seer_docking.fov_guard import (
    FovGuardParams, TagFovGuard, camera_points_from_tag, project_camera_points,
)
from seer_docking.model import VelocityCommand


def make_guard():
    return TagFovGuard(FovGuardParams(activation_depth_m=3., soft_margin_px=120., hard_margin_px=64.))


def test_live_screenshot_eighteen_mm_approach_and_steering_are_not_stopped():
    target = dict(x_m=.00828, z_m=.12638, yaw_deg=0.)
    sample = dict(x_m=.00764, z_m=.14463, yaw_deg=.08,
                  angle_reliable=True, yaw_usable=True)
    proposal = propose(target, sample)
    command = VelocityCommand(proposal.v_mps, proposal.w_rps)
    assert command.v == pytest.approx(.005)
    assert abs(command.omega) > 0.  # old <=6mm / zero-yaw exception cannot help

    k = np.array([[600., 0., 320.], [0., 600., 240.], [0., 0., 1.]])
    mount = np.eye(4)
    mount[:3, :3] = [[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]]
    pose = np.eye(4)
    pose[:3, :3] = np.diag([1., -1., -1.])
    pose[:3, 3] = [.00764, ((479.-111.6-600.*.02/.14463)-240.)*.14463/600., .14463]
    corners = project_camera_points(camera_points_from_tag(pose, .04), k)
    guard = make_guard()
    old = guard.filter_detection(command, pose, .04, mount, k, (640, 480),
                                 0., 0., .10, .10, .15, .30)
    assert old.current_margin_px == pytest.approx(111.6)
    assert old.command.v == 0.
    assert old.reason == 'FOV recovery'

    result = guard.filter_marker_roi_tracking(command, corners, (640, 480), tracking_valid=True)
    assert result.command == command
    assert not result.limited
    assert result.reason == 'MARKER_ROI_TRACKING'


@pytest.mark.parametrize('margin', [0., 4., 32., 63., 111.6, 119., 125.])
@pytest.mark.parametrize('command', [VelocityCommand(.004, .0013), VelocityCommand(.020, -.01),
                                  VelocityCommand(.050, 0.), VelocityCommand(0., .01)])
def test_detected_in_frame_roi_does_not_apply_fov_margin_or_speed_exceptions(margin, command):
    corners = np.array([[200., margin], [350., margin], [350., margin+100.], [200., margin+100.]])
    result = make_guard().filter_marker_roi_tracking(command, corners, (640, 480), tracking_valid=True)
    assert result.command == command
    assert not result.limited
    assert 'recovery' not in result.reason.lower()


@pytest.mark.parametrize('corners', [
    None, np.zeros((4, 2)), np.zeros((3, 2)), np.full((4, 2), np.nan),
    np.array([[-1., 100.], [150., 100.], [150., 200.], [-1., 200.]]),
    np.array([[100., 400.], [200., 400.], [200., 480.], [100., 480.]]),
])
def test_missing_or_out_of_frame_roi_stops_instead_of_recovering(corners):
    result = make_guard().filter_marker_roi_tracking(
        VelocityCommand(.004, .0013), corners, (640, 480), tracking_valid=True)
    assert result.command == VelocityCommand(0., 0.)
    assert result.reason == 'MARKER_ROI_REACQUIRE_STOP'


def test_hold_or_approximate_display_roi_is_not_a_fresh_tracking_sample():
    corners = np.array([[200., 100.], [350., 100.], [350., 200.], [200., 200.]])
    guard = make_guard()
    command = VelocityCommand(.004, .0013)
    assert guard.filter_marker_roi_tracking(command, corners, (640, 480), tracking_valid=True).command == command
    held = guard.filter_marker_roi_tracking(command, corners, (640, 480), tracking_valid=False)
    assert held.command == VelocityCommand(0., 0.)
    resumed = guard.filter_marker_roi_tracking(command, corners, (640, 480), tracking_valid=True)
    assert resumed.command == command


@pytest.mark.parametrize('command', [VelocityCommand(float('nan'), 0.), VelocityCommand(.004, float('inf'))])
def test_nonfinite_command_never_passes_roi_gate(command):
    corners = np.array([[200., 100.], [350., 100.], [350., 200.], [200., 200.]])
    result = make_guard().filter_marker_roi_tracking(command, corners, (640, 480), tracking_valid=True)
    assert result.command == VelocityCommand(0., 0.)
