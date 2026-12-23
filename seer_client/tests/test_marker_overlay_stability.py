"""PnP target overlay, teaching roundtrip, and fail-closed steering filtering."""
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from seer_client.marker_target import PnpCreepStabilizer, save_from_capture, load_target, target_path
from seer_client.docking_action import _draw_legacy_camera_preview


def test_stabilizer_filters_small_jitter_without_pretending_measurement_is_stable():
    f = PnpCreepStabilizer()
    result = None
    for i, noise in enumerate([0.0001, -0.0002, 0.0003, -0.0001, 0.0]):
        result = f.update(i * 0.04, {"x_m": 0.010 + noise, "y_m": 0.0, "z_m": 0.300 - noise, "yaw_deg": 0.2})
    assert result is not None
    assert abs(result["x_m"] - .010) < .0002
    assert f.spread_x_mm < 1
    assert f.reason == "PNP_MEDIAN_READY"
    # Sudden gross outlier: no re-use of last good pose for commanding.
    assert f.update(.21, {"x_m": .030, "y_m": 0.0, "z_m": .300, "yaw_deg": .2}) is None
    assert f.reason == "PNP_SPIKE_REACQUIRE"
    assert f.update(.25, None) is None
    assert f.reason == "MARKER_LOST"


def test_taught_pixels_are_validated_and_roundtrip(tmp_path: Path):
    capture = {"stable": True, "samples": 18, "x_m": 0.0, "y_m": 0.0, "z_m": 0.10,
               "yaw_deg": 1.0, "spread_x_mm": 0.6, "spread_z_mm": 0.8,
               "spread_yaw_deg": 0.2, "corners_px": [[250,170],[350,170],[350,270],[250,270]],
               "frame_width_px": 640, "frame_height_px": 480}
    p = target_path(tmp_path)
    result = save_from_capture(p, capture, robot_ip="192.0.2.1", tag_id=4,marker_dictionary="DICT_4X4_50")
    assert result["corners_px"][0] == [250,170]
    assert load_target(p, robot_ip="192.0.2.1", tag_id=4)["frame_width_px"] == 640


def test_camera_overlay_contains_distinct_saved_and_live_outline():
    source = SimpleNamespace(camera_matrix=np.asarray([[600,0,320],[0,600,240],[0,0,1]],float),has_depth=False)
    det = SimpleNamespace(corners_px=np.asarray([[255,175],[355,175],[355,275],[255,275]],float))
    target = {"x_m": 0.0,"y_m":0.0,"z_m":0.10,"yaw_deg":0.0,"tag_size_m":0.04,
              "corners_px":[[230,150],[330,150],[330,250],[230,250]],
              "frame_width_px":640,"frame_height_px":480}
    output, _metrics = _draw_legacy_camera_preview(
        np.zeros((480,640,3),dtype=np.uint8),None,
        source=source,detector=None,detection=det,t_base_camera=np.eye(4),t_marker_dock=np.eye(4),
        cfg={"camera":{"preview_rgb_width_px":640,"preview_rgb_height_px":480}},depth_cfg={},
        clearance_m=1,control_valid=True,control_note="",display_metrics={},
        taught_marker_target=target, marker_measurement={"x_m":0.001,"z_m":.102,"yaw_deg":0.5},
        marker_gate={"dx_mm":1.0,"dz_mm":2.0,"dyaw_deg":0.5,"ok":False})
    assert output.shape == (480,640,3)
    assert output[150,230,0] > 200 and output[150,230,2] > 200  # saved magenta
    assert output[175,255,1] > 160  # live green


def test_far_coarse_marker_is_trackable_and_transition_to_strict_requires_new_samples():
    from seer_client.marker_target import PnpCreepStabilizer
    f = PnpCreepStabilizer()
    t = 100.0
    out = None
    for i in range(5):
        out = f.update(t+i*.05, {'x_m':.01+i*.0007,'y_m':0.,
                 'z_m':1.2+i*.003,'yaw_deg':10.+i*2.,'angle_reliable':False})
    assert out is not None and out['angle_reliable'] is False
    assert f.reason == 'PNP_COARSE_XZ_YAW_UNSTABLE'
    out=f.update(t+.30,{'x_m': .011, 'y_m':0.,'z_m':.50,
                  'yaw_deg':1.,'angle_reliable':True})
    assert out is None
    assert f.reason == 'ACQUIRING'
