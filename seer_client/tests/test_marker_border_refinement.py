import cv2
import numpy as np
import pytest

from seer_client.marker_target import load_target, save_from_capture
from seer_docking.vision import (
    MARKER_BORDER_POSE_MODEL,
    SquareMarkerPoseDetector,
    _refine_border_corners,
    marker_horizontal_pitch_deg,
)


CAMERA_MATRIX = np.array([[660., 0., 240.], [0., 660., 180.], [0., 0., 1.]])
DISTORTION = np.zeros(5)
TAG_SIZE = .04


def marker_frame(yaw_deg):
    angle = np.deg2rad(yaw_deg)
    c, s = np.cos(angle), np.sin(angle)
    rotation = np.array([[c, 0., -s], [0., -1., 0.], [-s, 0., -c]])
    corners_3d = np.array([[-1., 1., 0.], [1., 1., 0.], [1., -1., 0.], [-1., -1., 0.]]) * TAG_SIZE / 2
    corners, _ = cv2.projectPoints(corners_3d, cv2.Rodrigues(rotation)[0],
                                  np.array([.012, -.002, .148]), CAMERA_MATRIX, DISTORTION)
    corners = corners.reshape(4, 2).astype(np.float32)
    pattern = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), 4, 384)
    pattern = (pattern.astype(np.float32) * .86 + 14).astype(np.uint8)
    high_res_source = np.array([[-.5, -.5], [383.5, -.5], [383.5, 383.5], [-.5, 383.5]], np.float32)
    transform = cv2.getPerspectiveTransform(high_res_source, (corners + .5) * 3 - .5)
    high_res = cv2.warpPerspective(pattern, transform, (1440, 1080), borderValue=234)
    image = cv2.resize(high_res, (480, 360), interpolation=cv2.INTER_AREA)
    image = cv2.GaussianBlur(image, (5, 5), .8)
    pose = np.eye(4)
    pose[:3, :3] = rotation
    return image, corners, marker_horizontal_pitch_deg(pose)


def detector(refine):
    return SquareMarkerPoseDetector(CAMERA_MATRIX, DISTORTION, TAG_SIZE, 4, "DICT_4X4_50",
                                    border_line_refinement=refine, corner_smoothing_alpha=.28)


@pytest.mark.parametrize("yaw", [-4., 1.6, 8.])
def test_border_reduces_corner_error_and_preserves_physical_yaw_when_marker_turns(yaw):
    image, corners, expected_yaw = marker_frame(yaw)
    jitter = np.array([[.31, -.55], [-.20, .45], [.36, .47], [-.39, -.21]], dtype=np.float32)
    input_corners = corners + jitter
    refined = _refine_border_corners(cv2, image, input_corners, CAMERA_MATRIX, DISTORTION)
    assert refined is not None
    assert np.linalg.norm(refined - corners) < .55 * np.linalg.norm(input_corners - corners)
    estimated = detector(True).detect(image)
    assert estimated.corner_source == "BORDER_LINES"
    assert abs(estimated.marker_pitch_raw_deg - expected_yaw) < 1.0


def test_inconclusive_edges_return_original_detector_pose(monkeypatch):
    image, corners, _ = marker_frame(4.)
    low_contrast = (120 + image.astype(float) * .025).astype(np.uint8)
    assert _refine_border_corners(cv2, low_contrast, corners, CAMERA_MATRIX, DISTORTION) is None
    base, tuned = detector(False), detector(True)
    for instance in (base, tuned):
        monkeypatch.setattr(instance, "_target_corners", lambda frame: corners.copy())
    before, after = base.detect(low_contrast), tuned.detect(low_contrast)
    assert after.corner_source == "SUBPIX_FALLBACK"
    np.testing.assert_array_equal(after.t_camera_marker, before.t_camera_marker)


def test_fixed_marker_border_fit_reduces_angle_jitter_from_noisy_corners(monkeypatch):
    image, corners, _ = marker_frame(2.5)
    rng = np.random.default_rng(21)
    observations = [corners + rng.uniform(-.42, .42, (4, 2)).astype(np.float32)
                    for _ in range(32)]
    angle_spread = []
    for enabled in (False, True):
        reader = iter(observations)
        instance = detector(enabled)
        monkeypatch.setattr(instance, "_target_corners", lambda frame: next(reader))
        poses = [instance.detect(image) for _ in observations]
        angle_spread.append(np.std([pose.marker_pitch_raw_deg for pose in poses[5:]]))
        if enabled:
            assert all(pose.corner_source == "BORDER_LINES" for pose in poses)
    assert angle_spread[1] < .8 * angle_spread[0]


def test_saved_target_retains_estimator_model_without_changing_legacy_targets(tmp_path):
    path = tmp_path / "target.json"
    capture = dict(stable=True, samples=20, x_m=.012, y_m=0., z_m=.148, yaw_deg=1.6,
                   spread_x_mm=.08, spread_z_mm=.15, spread_yaw_deg=.12)
    params = dict(robot_ip="192.0.2.40", tag_id=4, marker_dictionary="DICT_4X4_50")
    save_from_capture(path, capture, **params)
    assert "camera_pose_model" not in load_target(path, robot_ip=params["robot_ip"], tag_id=4)
    save_from_capture(path, dict(capture, camera_pose_model=MARKER_BORDER_POSE_MODEL), **params)
    assert load_target(path, robot_ip=params["robot_ip"], tag_id=4)["camera_pose_model"] == MARKER_BORDER_POSE_MODEL
