"""Regression for operator stop, saved-target overlay and target-aware depth safety."""
from math import inf, isinf, radians
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from seer_client.marker_creep import propose
from seer_client.docking_action import _application_depth_roi_clearance, _draw_legacy_camera_preview

ROOT=Path(__file__).resolve().parents[1] / "src" / "seer_client"


def test_one_degree_per_second_angular_limit():
    target={"x_m":0.0,"z_m":0.10,"yaw_deg":0.0}
    p=propose(target,{"x_m":.012,"z_m":.28,"yaw_deg":3.0})
    assert p.reason == "FORWARD_CREEP"
    assert abs(p.w_rps) <= radians(1.0)+1e-12
    assert abs(p.w_rps) >= .01


def test_real_sense_roi_stop_is_disabled_only_for_marker_mode():
    assert isinf(_application_depth_roi_clearance(0.12, "marker"))
    assert isinf(_application_depth_roi_clearance(0.20, "marker"))
    assert isinf(_application_depth_roi_clearance(float("nan"), "marker"))
    assert _application_depth_roi_clearance(0.12, "classic") == 0.12
    assert _application_depth_roi_clearance(0.20, "classic") == 0.20


def test_marker_depth_roi_does_not_feed_hard_stop():
    code=(ROOT/'docking_action.py').read_text(encoding='utf-8')
    assert 'marker_guard_clearance_m = _application_depth_roi_clearance(clearance_m, dock_mode)' in code
    assert 'lidar_clearance_m=marker_guard_clearance_m' in code
    assert 'obstacle_stop = bool(math.isfinite(marker_guard_clearance_m)' in code
    assert '"marker_depth_guard": "DISABLED_IN_MARKER"' in code


def test_red_line_joins_saved_target_and_live_marker_not_optical_centre():
    source = SimpleNamespace(camera_matrix=np.array([[600,0,320],[0,600,240],[0,0,1]],float),has_depth=False)
    det=SimpleNamespace(corners_px=np.array([[255,175],[355,175],[355,275],[255,275]],float))
    target={"x_m":0.0,"y_m":0.0,"z_m":.1,"yaw_deg":0.0,"tag_size_m":.04,
            "corners_px":[[230,180],[330,180],[330,280],[230,280]],
            "frame_width_px":640,"frame_height_px":480}
    output,_=_draw_legacy_camera_preview(np.zeros((480,640,3),dtype=np.uint8),None,
        source=source,detector=None,detection=det,t_base_camera=np.eye(4),t_marker_dock=np.eye(4),
        cfg={"camera":{"preview_rgb_width_px":640,"preview_rgb_height_px":480}},
        depth_cfg={},clearance_m=1.0,control_valid=True,control_note="",display_metrics={},
        taught_marker_target=target,marker_measurement={"x_m":.002,"z_m":.105,"yaw_deg":.5},
        marker_gate={"dx_mm":2,"dz_mm":5,"dyaw_deg":.5,"ok":False})
    # line passes from goal (280,230) to live (305,225), not from (320,240).
    px=output[227,292]
    assert px[2] > 170 and px[0] < 90 and px[1] < 90,px
    off=output[238,317]
    assert off[2] < 130,off


def test_webui_stop_button_uses_immediate_async_cancel():
    s=(ROOT/'webui.py').read_text(encoding='utf-8')
    assert 'data-dock-cancel="1"' in s
    assert 'form[data-dock-cancel]' in s
    assert 'seerCancelActiveAction' in s
    b=(ROOT/'bridge.py').read_text(encoding='utf-8')
    assert 'task.cancel()' in b and '_abort_docking_control_transport(vehicle)' in b
    assert 'controller_message = await _safe_stop(vehicle)' in b
