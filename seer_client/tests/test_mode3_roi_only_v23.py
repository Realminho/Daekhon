from collections import deque
from types import SimpleNamespace

import numpy as np
import pytest

from seer_docking.vision import SquareMarkerPoseDetector, _predict_coherent_corners


def filter_state(enabled=True):
    return SimpleNamespace(_filtered_corners_px=None, _corner_history=deque(maxlen=5),
        corner_motion_reset_px=18., corner_outlier_px=1., corner_smoothing_alpha=.28,
        coherent_scale_filter=enabled, corner_filter_reset=False)


def run_filter(state, raw):
    result=SquareMarkerPoseDetector._filter_corners(state, raw)
    state._filtered_corners_px=result.copy()
    return result


def project(z, x=.0154):
    u=640+1000*x/z; side=40/z
    return np.array([[u-side/2,360-side/2],[u+side/2,360-side/2],
                     [u+side/2,360+side/2],[u-side/2,360+side/2]],dtype=np.float32)


@pytest.mark.parametrize('speed', [.005,.0125,.020,.025])
@pytest.mark.parametrize('x', [-.020,0.,.0154,.01745,.030])
def test_smooth_approach_has_no_reset_or_coordinate_step(speed,x):
    state=filter_state(); measurements=[]; resets=[]
    for i,z in enumerate(np.arange(.200,.095,-speed/30)):
        raw=project(z,x); points=run_filter(state,raw)
        side=np.mean(np.linalg.norm(np.roll(points,-1,axis=0)-points,axis=1))
        estimated_z=40/side
        estimated_x=(points[:,0].mean()-640)*estimated_z/1000
        measurements.append((z,estimated_z,estimated_x))
        if state.corner_filter_reset:resets.append(i)
    assert resets == [0]
    values=np.asarray(measurements)
    assert np.max(values[:,1]-values[:,0]) < .004
    assert np.max(np.abs(np.diff(values[:,1]))) < speed/30 + .00002
    assert np.max(np.abs(np.diff(values[:,2]))) < .00015


def test_one_corner_spike_is_still_limited_without_moving_other_corners():
    state=filter_state(); base=project(.15)
    for _ in range(8):run_filter(state,base)
    raw=base.copy();raw[1]+=[15.,-12.]
    points=run_filter(state,raw)
    assert np.linalg.norm(points[1]-base[1]) < .4
    assert np.max(np.linalg.norm(points[[0,2,3]]-base[[0,2,3]],axis=1)) < .01
    assert not state.corner_filter_reset


def test_scale_and_rotation_are_coherent_but_fourth_corner_is_an_outlier():
    base=project(.15);theta=.01
    rotation=np.array([[np.cos(theta),-np.sin(theta)],[np.sin(theta),np.cos(theta)]])
    expected=(base-base.mean(axis=0))@rotation.T*1.02+base.mean(axis=0)+[2.,-1.]
    raw=expected.copy();raw[2]+=[8.,-9.]
    predicted=_predict_coherent_corners(base,raw)
    np.testing.assert_allclose(predicted,expected,atol=.0002)


def test_stationary_target_and_small_jitter_keep_temporal_smoothing():
    state=filter_state();base=project(.15)
    for _ in range(8):np.testing.assert_allclose(run_filter(state,base),base,atol=.0002)
    points=run_filter(state,base+.6)
    assert 0 < float(np.mean(points-base)) < .3


def test_reacquisition_and_fast_translation_still_drop_old_history():
    state=filter_state();base=project(.15)
    run_filter(state,base)
    np.testing.assert_allclose(run_filter(state,base+[35,0]),base+[35,0])
    assert state.corner_filter_reset
    raw=project(.12)
    np.testing.assert_allclose(SquareMarkerPoseDetector._filter_corners(state,raw,reacquired=True),raw)
    assert len(state._corner_history)==1


def test_mode2_legacy_filter_is_unchanged_when_not_enabled():
    state=filter_state(False);z_values=[]
    for z in np.arange(.2,.095,-.0125/30):
        points=run_filter(state,project(z))
        side=np.mean(np.linalg.norm(np.roll(points,-1,axis=0)-points,axis=1))
        z_values.append(40/side)
    assert np.min(np.diff(z_values)) < -.01


def test_degenerate_corner_prediction_is_finite():
    before=np.zeros((4,2));after=np.ones((4,2))
    assert np.isfinite(_predict_coherent_corners(before,after)).all()


def test_real_pnp_detector_follows_smooth_corners_and_exports_diagnostics(monkeypatch):
    cv2=pytest.importorskip('cv2')
    k=np.array([[1000.,0.,640.],[0.,1000.,360.],[0.,0.,1.]])
    detector=SquareMarkerPoseDetector(k,np.zeros(5),.04,4,'DICT_4X4_50',
        corner_smoothing_alpha=.28,coherent_scale_filter=True)
    poses=[]
    for z in np.arange(.20,.10,-.0125/30):
        points,_=cv2.projectPoints(detector.object_points,np.array([np.pi,0.,0.]),
            np.array([.0154,0.,z]),k,np.zeros(5))
        raw=points.reshape(4,2)
        monkeypatch.setattr(detector,'_target_corners',lambda frame:raw.copy())
        detection=detector.detect(np.zeros((720,1280,3),dtype=np.uint8))
        assert detection is not None and detection.reprojection_error_px<.01
        assert detection.corner_filter_version=='MODE3_ROI_SIMILARITY_V23'
        assert detection.corner_filter_lag_px<8
        poses.append(detection.t_camera_marker[:3,3].copy())
    poses=np.asarray(poses)
    assert np.max(np.abs(np.diff(poses[:,2])))<.00045
    assert np.max(np.abs(np.diff(poses[:,0])))<.00015
