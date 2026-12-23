"""Exercise 2.33px current-frame PnP at the method-3 motion limit."""
import numpy as np
import pytest
cv2 = pytest.importorskip("cv2")
from seer_docking.vision import SquareMarkerPoseDetector
from seer_client.docking_action import _motion_reprojection_limit
from seer_client.marker_target import measurement_from_pnp


def scene(target_mode="marker_charge_creep"):
    k = np.array([[600., 0., 320.], [0., 600., 240.], [0., 0., 1.]])
    limit = _motion_reprojection_limit({}, "marker", target_mode)
    detector = SquareMarkerPoseDetector(k, np.zeros(5), .04, 4, "DICT_4X4_50",
        corner_smoothing_alpha=1., corner_median_window=1, max_reprojection_error_px=limit)
    raw, _ = cv2.projectPoints(detector.object_points, np.array([3.10, .06, -.03]),
                              np.array([-.027, .01, .212]), k, np.zeros(5))
    return detector, raw.reshape(4, 2), limit


def distorted_at_error(detector, raw, target):
    low, high = 0., 30.
    for _ in range(32):
        mid = (low + high) / 2
        points = raw.copy()
        points[0] += [mid, -mid]
        if detector._solve_pose(points)[0] < target: low = mid
        else: high = mid
    return points


@pytest.mark.parametrize('target_mode', ['marker', 'marker_charge_creep'])
def test_current_233px_frame_is_accepted_and_bad_frame_is_rejected(monkeypatch, target_mode):
    detector, raw, limit = scene(target_mode)
    assert limit == 3.
    points = distorted_at_error(detector, raw, 2.33)
    monkeypatch.setattr(detector, "_target_corners", lambda frame: points.copy())
    found = detector.detect(np.zeros((480, 640, 3), dtype=np.uint8))
    assert found.reprojection_error_px == pytest.approx(2.33, abs=.001)
    assert found.angle_reliable
    assert measurement_from_pnp(found, max_reprojection_error_px=limit) is not None
    assert measurement_from_pnp(found, max_reprojection_error_px=2.) is None
    points = distorted_at_error(detector, raw, 3.5)
    monkeypatch.setattr(detector, "_filter_corners", lambda current, **kw: current.copy())
    found = detector.detect(np.zeros((480, 640, 3), dtype=np.uint8))
    assert found.reprojection_error_px > 3.
    assert measurement_from_pnp(found, max_reprojection_error_px=limit) is None
    assert detector._last_rotation is None and detector._filtered_corners_px is None
    monkeypatch.setattr(detector, "_target_corners", lambda frame: None)
    assert detector.detect(np.zeros((480, 640, 3), dtype=np.uint8)) is None


def test_classic_keeps_two_pixel_limit():
    assert _motion_reprojection_limit({}, "classic", "marker") == 2.


def test_mode3_still_retries_raw_corners_above_two_pixels(monkeypatch):
    detector, raw, _ = scene()
    filtered = distorted_at_error(detector, raw, 2.33)
    monkeypatch.setattr(detector, "_filter_corners", lambda *a, **k: filtered.copy())
    monkeypatch.setattr(detector, "_target_corners", lambda frame: raw.copy())
    found = detector.detect(np.zeros((480, 640, 3), dtype=np.uint8))
    assert found.pose_source == "RAW_CORNERS_RECOVERY"
    assert found.reprojection_error_px < .01

