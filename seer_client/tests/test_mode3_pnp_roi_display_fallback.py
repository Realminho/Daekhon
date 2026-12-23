"""Mode-3 diagnostic-only optical hold and approximate four-corner ROI fallback."""
from types import SimpleNamespace

import numpy as np
import pytest

from seer_client.marker_target import (
    MarkerDisplayHold, PnpCreepStabilizer, estimate_roi_center_xz,
    evaluate, measurement_from_pnp,
)


def test_roi_approx_recovers_xz_from_corners_but_never_invents_yaw():
    k = np.asarray([[600., 0., 320.], [0., 600., 240.], [0., 0., 1.]])
    z = 0.4
    size_px = 60.  # 0.04m marker at 0.4m, 600px focal length
    corners = np.asarray([[290., 210.], [350., 210.], [350., 270.], [290., 270.]])
    result = estimate_roi_center_xz(corners, k, 0.04)
    assert result['x_m'] == pytest.approx(0.0, abs=1e-7)
    assert result['z_m'] == pytest.approx(z, abs=1e-7)
    assert 'yaw_deg' not in result
    assert estimate_roi_center_xz(np.zeros((4, 2)), k, .04) is None
    assert estimate_roi_center_xz(corners, k, -1.) is None


def test_high_reprojection_roi_visible_but_strict_pnp_remains_invalid():
    mat = np.eye(4)
    mat[2, 3] = .4
    det = SimpleNamespace(t_camera_marker=mat, reprojection_error_px=5.,
                          angle_reliable=True)
    assert measurement_from_pnp(det, max_reprojection_error_px=3.) is None
    assert evaluate({'x_m': 0., 'z_m': .4, 'yaw_deg': 0.},
                    x_m=None, z_m=None, yaw_deg=None,
                    tag_valid=False, source='ARUCO_PNP')['ok'] is False


def test_display_hold_age_and_reacquire_does_not_create_success():
    hold = MarkerDisplayHold()
    assert hold.observe(1.0, None) == (None, False, None)
    sample = {'x_m': .01, 'y_m': 0., 'z_m': .4, 'yaw_deg': .2, 'angle_reliable': True}
    _, held, age = hold.observe(1.0, sample)
    assert not held and age == 0.
    data, held, age = hold.observe(2., None)
    assert held and age == pytest.approx(1000.)
    assert data == sample
    # With the PnP input None the live target gate must still fail.
    target = dict(sample, x_tolerance_m=.0015, z_tolerance_m=.001, yaw_tolerance_deg=1.)
    assert evaluate(target, x_m=None, z_m=None, yaw_deg=None,
                    tag_valid=False, source='ARUCO_PNP')['ok'] is False
    _, held, age = hold.observe(3.0, sample)
    assert not held and age == 0.


def test_mode3_filter_preserves_short_history_but_never_moves_on_missing_frames():
    f = PnpCreepStabilizer(max_age_s=.85, preserve_short_dropouts=True)
    data = {'x_m': .01, 'y_m': 0., 'z_m': .5, 'yaw_deg': .2, 'angle_reliable': True}
    for i in range(4):
        f.update(i * .05, data)
    assert f.reason == 'PNP_MEDIAN_READY'
    assert f.update(.2, None) is None
    assert f.reason == 'PNP_MISSING_WAIT_FRESH'
    assert f.update(.25, data) is not None
    assert f.update(.8, None) is None
    assert f.reason == 'MARKER_LOST'
