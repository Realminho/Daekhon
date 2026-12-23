"""Use calibrated synthetic corners to exercise PnP recovery, without a camera."""
import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

from seer_docking.vision import SquareMarkerPoseDetector
from seer_client.marker_target import measurement_from_pnp


@pytest.fixture
def scene():
    k = np.array([[600., 0., 320.], [0., 600., 240.], [0., 0., 1.]])
    detector = SquareMarkerPoseDetector(k, np.zeros(5), .04, 4, "DICT_4X4_50",
        corner_smoothing_alpha=.28, max_reprojection_error_px=2.)
    rvec = np.array([3.10, .06, -.03])
    tvec = np.array([-.027, .01, .212])
    points, _ = cv2.projectPoints(detector.object_points, rvec, tvec, k, np.zeros(5))
    return detector, points.reshape(4, 2), tvec


def test_bad_temporal_geometry_recovers_using_current_raw_corners(scene, monkeypatch):
    detector, raw, expected_t = scene
    filtered = raw.copy()
    filtered[0] += [12., -12.]
    assert detector._solve_pose(filtered)[0] > 2.
    monkeypatch.setattr(detector, "_target_corners", lambda frame: raw.copy())
    monkeypatch.setattr(detector, "_filter_corners", lambda *args, **kw: filtered.copy())
    found = detector.detect(np.zeros((480, 640, 3), dtype=np.uint8))
    assert found.pose_source == "RAW_CORNERS_RECOVERY"
    assert found.pre_recovery_reprojection_error_px > 2.
    assert found.reprojection_error_px < .01
    np.testing.assert_allclose(found.t_camera_marker[:3, 3], expected_t, atol=1e-5)
    np.testing.assert_array_equal(found.corners_px, raw)
    np.testing.assert_array_equal(detector._filtered_corners_px, raw)
    assert len(detector._corner_history) == 1
    assert measurement_from_pnp(found) is not None


def test_bad_raw_geometry_still_fails_quality_gate_and_clears_history(scene, monkeypatch):
    detector, raw, _ = scene
    monkeypatch.setattr(detector, "_target_corners", lambda frame: raw.copy())
    frame = np.zeros((480, 640, 3), dtype=np.uint8)
    assert detector.detect(frame).reprojection_error_px < .01
    assert detector._last_rotation is not None
    bad = raw.copy()
    bad[0] += [16., -16.]
    monkeypatch.setattr(detector, "_target_corners", lambda frame: bad.copy())
    monkeypatch.setattr(detector, "_filter_corners", lambda *args, **kw: bad.copy())
    found = detector.detect(frame)
    assert found.reprojection_error_px > 2.
    assert measurement_from_pnp(found) is None
    assert detector._last_rotation is None
    assert detector._filtered_corners_px is None
    assert not detector._corner_history
    assert detector._pitch_filter.value_deg is None


def test_lm_refinement_cannot_replace_a_better_initial_solution(scene, monkeypatch):
    detector, raw, _ = scene

    def worse_refinement(object_points, image_points, k, dist, rvec, tvec):
        tvec = tvec.copy()
        tvec[0] += .02
        return rvec, tvec

    monkeypatch.setattr(cv2, "solvePnPRefineLM", worse_refinement)
    assert detector._solve_pose(raw)[0] < .01


def test_good_filtered_frame_does_not_need_a_raw_retry(scene, monkeypatch):
    detector, raw, _ = scene
    monkeypatch.setattr(detector, "_target_corners", lambda frame: raw.copy())
    solve = detector._solve_pose
    attempts = []

    def count(points):
        attempts.append(points)
        return solve(points)

    monkeypatch.setattr(detector, "_solve_pose", count)
    found = detector.detect(np.zeros((480, 640, 3), dtype=np.uint8))
    assert found.pose_source == "FILTERED_CORNERS"
    assert len(attempts) == 1


@pytest.mark.parametrize("limit", [0., -1., float("nan"), float("inf")])
def test_invalid_quality_gate_is_rejected(scene, limit):
    detector, _, _ = scene
    with pytest.raises(ValueError, match="max_reprojection_error_px"):
        SquareMarkerPoseDetector(detector.k, detector.dist, .04, 4, "DICT_4X4_50",
                                 max_reprojection_error_px=limit)
