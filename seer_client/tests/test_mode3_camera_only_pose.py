"""Marker alignment for modes 2 and 3 uses fresh camera pose."""
from pathlib import Path

import pytest

from seer_client.docking_action import _mode3_camera_only_pose


@pytest.mark.parametrize("dock_mode,target_mode,expected", [
    ("classic", "marker", False),
    ("classic", "marker_charge_creep", False),
    ("marker", "marker", True),
    ("marker", "marker_charge_creep", True),
])
def test_marker_alignment_is_optical_only(dock_mode, target_mode, expected):
    assert _mode3_camera_only_pose(dock_mode, target_mode) is expected


def test_marker_alignment_sensor_pipeline_masks_pose_fusion():
    source = (Path(__file__).resolve().parents[1] / "src" / "seer_client" / "docking_action.py").read_text()
    assert 'lidar_enabled = bool(lidar_cfg.get("enabled", True)) and not mode3_camera_only' in source
    assert 'if lidar_enabled and laser_task is None' in source
    assert 'if not mode3_camera_only and measured is not None and measurement_covariance is not None:' in source
    assert 'if not mode3_camera_only and localization_ok and fusion_map_pose is not None:' in source
    assert 'marker_display_hold = MarkerDisplayHold() if mode3_optical_hold else None' in source
    assert 'marker_tracking_measurement = measurement_from_pnp(' in source
    assert 'marker_roi_approx = estimate_roi_center_xz(' in source
