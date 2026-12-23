"""Pure safety/geometry tests, no camera or robot required."""

from pathlib import Path

import pytest

from seer_client.marker_target import (
    evaluate, load_target, save_from_capture, target_path, wrap_deg, measurement_from_pnp,
)


def _capture():
    return {
        "stable": True, "samples": 30,
        "x_m": -0.003, "y_m": 0.023, "z_m": 0.345,
        "yaw_deg": 0.5, "base_wall_distance_m": 0.72,
        "spread_x_mm": 0.7, "spread_z_mm": 1.0,
        "spread_yaw_deg": 0.21,
    }


def _save(tmp_path):
    p = target_path(tmp_path)
    target = save_from_capture(
        p, _capture(), robot_ip="192.0.2.8", tag_id=4,
        marker_dictionary="DICT_4X4_50", camera_serial="test",
        camera_mount={"xyz_m": [0.1, 0.0, 0.2], "rpy_deg": [0, 0, 0]},
    )
    return p, target


def test_file_roundtrip_and_y_is_diagnostic_only(tmp_path: Path):
    p, target = _save(tmp_path)
    runtime_target = load_target(p, robot_ip="192.0.2.8", tag_id=4)
    assert runtime_target.pop("final_approach_speed_mps") == pytest.approx(.005)
    assert runtime_target == target
    # Y can differ: it cannot be independently corrected by a differential AMR.
    assert evaluate(target, x_m=-0.0025, z_m=0.3455, yaw_deg=1.4,
                    tag_valid=True, source="ARUCO_PNP")["ok"] is True


def test_gate_bounds_and_depth_failure(tmp_path: Path):
    _, target = _save(tmp_path)
    assert not evaluate(target, x_m=-0.0014, z_m=0.345,
                        yaw_deg=0.5, tag_valid=True, source="ARUCO_PNP")["ok"]
    assert not evaluate(target, x_m=-0.003, z_m=0.3461,
                        yaw_deg=0.5, tag_valid=True, source="ARUCO_PNP")["ok"]
    assert not evaluate(target, x_m=-0.003, z_m=0.345,
                        yaw_deg=1.7, tag_valid=True, source="ARUCO_PNP")["ok"]
    assert not evaluate(target, x_m=-0.003, z_m=0.345,
                        yaw_deg=0.5, tag_valid=False, source="ARUCO_PNP")["ok"]
    assert not evaluate(target, x_m=-0.003, z_m=0.345,
                        yaw_deg=0.5, tag_valid=True, source="PNP_FALLBACK")["ok"]


def test_reject_mismatched_amr_id(tmp_path: Path):
    p, _target = _save(tmp_path)
    with pytest.raises(ValueError, match="robot_ip"):
        load_target(p, robot_ip="192.0.2.9", tag_id=4)
    with pytest.raises(ValueError, match="tag_id"):
        load_target(p, robot_ip="192.0.2.8", tag_id=7)


def test_capture_must_be_stable(tmp_path: Path):
    cap = _capture()
    cap["stable"] = False
    with pytest.raises(ValueError, match="stable"):
        save_from_capture(target_path(tmp_path), cap, robot_ip="x", tag_id=4,
                          marker_dictionary="DICT_4X4_50")
    assert not target_path(tmp_path).exists()


def test_yaw_wrapping():
    assert abs(wrap_deg(179.8 - (-179.8)) + 0.4) < 1e-9


def test_camera_only_capture_without_lidar_wall_distance(tmp_path):
    cap = _capture()
    cap["base_wall_distance_m"] = None
    p = target_path(tmp_path)
    saved = save_from_capture(p, cap, robot_ip="192.0.2.8", tag_id=4,
                              marker_dictionary="DICT_4X4_50")
    assert saved["base_wall_distance_m"] is None
    assert load_target(p, robot_ip="192.0.2.8", tag_id=4)["base_wall_distance_m"] is None


def test_pnp_measurement_is_used_independently_of_depth(tmp_path):
    import numpy as np
    from types import SimpleNamespace
    matrix = np.eye(4)
    matrix[:3, 3] = [-0.003, 0.022, 0.097]
    tag = SimpleNamespace(t_camera_marker=matrix, reprojection_error_px=0.12, angle_reliable=True)
    measured = measurement_from_pnp(tag)
    assert measured is not None
    assert measured["x_m"] == -0.003
    assert measured["z_m"] == 0.097
    # PnP near-field references under the former 120 mm RealSense minimum are supported.
    capture = _capture()
    capture["z_m"] = measured["z_m"]
    target = save_from_capture(target_path(tmp_path), capture,
                               robot_ip='192.0.2.8', tag_id=4, marker_dictionary='DICT_4X4_50')
    assert target["source"] == "ARUCO_PNP"


def test_pnp_measurement_rejects_unreliable_or_impossible_observation():
    import numpy as np
    from types import SimpleNamespace
    matrix = np.eye(4)
    matrix[2, 3] = 0.097
    tag = SimpleNamespace(t_camera_marker=matrix, reprojection_error_px=0.11, angle_reliable=False)
    assert measurement_from_pnp(tag) is None
    tag.angle_reliable = True
    tag.reprojection_error_px = 5.0
    assert measurement_from_pnp(tag) is None
    tag.reprojection_error_px = 0.11
    matrix[2, 3] = 0.03
    assert measurement_from_pnp(tag) is None


def test_old_rgbd_target_does_not_silently_mix_frames(tmp_path):
    from seer_client.marker_target import check_target
    _, target = _save(tmp_path)
    old = dict(target, schema=1, source='RGBD_WALL_PLANE')
    with pytest.raises(ValueError, match='schema'):
        check_target(old, robot_ip='192.0.2.8', tag_id=4)
    with pytest.raises(ValueError, match='ARUCO_PNP'):
        check_target(dict(target, source='RGBD_WALL_PLANE'), robot_ip='192.0.2.8', tag_id=4)


def test_far_small_tag_pose_is_reported_but_not_confirmed_as_docked():
    import numpy as np
    from types import SimpleNamespace
    mat = np.eye(4)
    mat[:3, 3] = [.02, .01, 1.2]
    tag = SimpleNamespace(t_camera_marker=mat, reprojection_error_px=.4,
                          angle_reliable=False)
    assert measurement_from_pnp(tag) is None
    estimate = measurement_from_pnp(tag, allow_unreliable_angle=True)
    assert estimate is not None
    assert estimate['z_m'] == 1.2
    assert estimate['angle_reliable'] is False
    target = _capture()
    gate = evaluate(target, x_m=target['x_m'], z_m=target['z_m'],
                    yaw_deg=target['yaw_deg'], tag_valid=True,
                    source='ARUCO_PNP', angle_reliable=False)
    assert gate['ok'] is False and gate['dx_mm'] == gate['dz_mm'] == 0.0
    assert gate['reason'] == 'COARSE_ANGLE_UNRELIABLE'


def test_x_1p5mm_boundary_z_and_angle_still_1mm_1deg(tmp_path: Path):
    _, target = _save(tmp_path)
    assert target["x_tolerance_m"] == pytest.approx(0.0015)
    def gate(x, z=.345, yaw=.5):
        return evaluate(target, x_m=x, z_m=z, yaw_deg=yaw,
                        tag_valid=True, source="ARUCO_PNP")
    assert gate(-.003 + .0015)["ok"]
    assert gate(-.003 - .0015)["ok"]
    assert not gate(-.003 + .00151)["ok"]
    assert gate(-.003, z=.3459, yaw=1.49)["ok"]
    assert not gate(-.003, z=.3461)["ok"]
    assert not gate(-.003, yaw=1.51)["ok"]
    assert gate(-.003)["x_tolerance_mm"] == pytest.approx(1.5)
    assert gate(-.003)["z_tolerance_mm"] == pytest.approx(1.0)

def test_prior_saved_target_normalizes_tolerance_metadata_without_moving_pose(tmp_path: Path):
    p, old = _save(tmp_path)
    from seer_client.marker_target import check_target
    old["x_tolerance_m"] = .001
    restored = check_target(old, robot_ip="192.0.2.8", tag_id=4)
    assert restored["x_m"] == old["x_m"]
    assert restored["x_tolerance_m"] == pytest.approx(.0015)
    assert evaluate(restored, x_m=old["x_m"]+.0014, z_m=old["z_m"],
                    yaw_deg=old["yaw_deg"], tag_valid=True, source="ARUCO_PNP")["ok"]
