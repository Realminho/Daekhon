"""User-editable marker near speed ceiling and final pose gates."""
import json

import pytest

from seer_client.marker_target import (
    load_tolerances, save_tolerances, load_target, save_from_capture, target_path,
)
from seer_client.marker_creep import propose

IP = "192.0.2.200"
TARGET = {'x_m': -0.003, 'z_m': 0.150, 'yaw_deg': 0.5}
MEASURE = {'x_m': -0.003, 'z_m': 0.155, 'yaw_deg': 0.5,
           'angle_reliable': True, 'yaw_usable': True,
           'control_stage': 'PRECISION_XZ_YAW'}


def test_default_setting_keeps_shared_near_crawl_speed():
    assert propose(TARGET, MEASURE).v_mps == pytest.approx(0.001875)


def test_operator_changes_speed_and_next_target_load_uses_it(tmp_path):
    cap = {'stable': True, 'samples': 18,
           'x_m': TARGET['x_m'], 'y_m': .020, 'z_m': TARGET['z_m'],
           'yaw_deg': TARGET['yaw_deg'], 'spread_x_mm': 0.4,
           'spread_z_mm': 0.6, 'spread_yaw_deg': 0.1}
    save_from_capture(target_path(tmp_path), cap, robot_ip=IP, tag_id=4,
                      marker_dictionary='DICT_4X4_50')
    save_tolerances(tmp_path, robot_ip=IP, x_tolerance_mm=1.5,
                    z_tolerance_mm=1.0, yaw_tolerance_deg=1.0,
                    final_approach_speed_mm_s=1.0)
    saved = load_tolerances(tmp_path, robot_ip=IP)
    assert saved['final_approach_speed_mps'] == pytest.approx(.001)
    target = load_target(target_path(tmp_path), robot_ip=IP, tag_id=4)
    assert propose(target, MEASURE).v_mps == pytest.approx(.001)
    assert json.loads(target_path(tmp_path).read_text())['z_m'] == pytest.approx(.150)


def test_previous_settings_without_speed_remain_compatible(tmp_path):
    (tmp_path / 'seer-docking-marker-tolerances.json').write_text(json.dumps({
        'schema': 1, 'robot_ip': IP, 'x_tolerance_mm': 1.5,
        'z_tolerance_mm': 1, 'yaw_tolerance_deg': 1,
    }))
    assert load_tolerances(tmp_path, robot_ip=IP)['final_approach_speed_mps'] == pytest.approx(.005)


@pytest.mark.parametrize('bad', [0, -1, .1, 10.1, 'x', float('nan'), float('inf')])
def test_reject_bad_speeds_without_corrupting_prior_config(tmp_path, bad):
    save_tolerances(tmp_path, robot_ip=IP, x_tolerance_mm=1.5,
                    z_tolerance_mm=1.0, yaw_tolerance_deg=1,
                    final_approach_speed_mm_s=4.5)
    path = tmp_path / 'seer-docking-marker-tolerances.json'
    before = path.read_bytes()
    with pytest.raises(ValueError):
        save_tolerances(tmp_path, robot_ip=IP, x_tolerance_mm=1.5,
                        z_tolerance_mm=1.0, yaw_tolerance_deg=1,
                        final_approach_speed_mm_s=bad)
    assert path.read_bytes() == before


def test_alignment_and_depth_stop_conditions_still_apply():
    t = dict(TARGET, final_approach_speed_mps=.010)
    assert propose(t, MEASURE).v_mps == pytest.approx(.001875)
    assert propose(t, dict(MEASURE, x_m=.003)).v_mps <= .001875
    assert propose(t, dict(MEASURE, z_m=.1505)).at_target
    assert propose(t, dict(MEASURE, z_m=.148)).v_mps == 0.0
    assert propose(t, dict(MEASURE, angle_reliable=False)).v_mps == 0.0
