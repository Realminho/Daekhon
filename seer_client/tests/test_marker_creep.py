"""Pure math tests for the *non-safety-bypassing* marker crawl proposal."""
from math import radians

import pytest

from seer_client.marker_creep import propose

TARGET = {'x_m': -0.003, 'z_m': 0.345, 'yaw_deg': 0.5}

def test_docked_returns_zero_speed():
    p=propose(TARGET, dict(TARGET))
    assert p.at_target and p.v_mps == p.w_rps == 0.0

def test_slow_forward_with_microsteering():
    p=propose(TARGET, {'x_m':.005,'z_m':.390,'yaw_deg':1.3})
    assert 0 < p.v_mps <= .050
    assert -radians(1) <= p.w_rps <= radians(1)
    assert p.w_rps < 0

def test_aligned_last_five_mm_keeps_near_crawl():
    # Only X and yaw aligned within ±1.5 mm / ±1°, with ~5 mm Z remaining.
    p=propose(TARGET, {'x_m':-.002,'z_m':.350,'yaw_deg':.6})
    assert p.reason == 'FORWARD_CREEP'
    assert p.v_mps == 0.001875


@pytest.mark.parametrize('sign', [-1, 1])
def test_mode2_x_steering_deadband_includes_one_mm(sign):
    aligned = dict(TARGET, x_m=TARGET['x_m'] + sign * .001, z_m=TARGET['z_m'] + .025)
    assert propose(TARGET, aligned, marker_target_mode='marker').x_component_rps == 0.
    assert propose(TARGET, aligned, marker_target_mode='marker_charge_creep').x_component_rps * sign < 0.

    outside = dict(aligned, x_m=TARGET['x_m'] + sign * .00101)
    assert propose(TARGET, outside, marker_target_mode='marker').x_component_rps * sign < 0.

    yaw_error = propose(TARGET, dict(aligned, yaw_deg=TARGET['yaw_deg'] + 1.5), marker_target_mode='marker')
    assert yaw_error.x_component_rps == 0. and yaw_error.yaw_component_rps != 0.


@pytest.mark.parametrize('mode', ['marker', 'marker_charge_creep'])
@pytest.mark.parametrize('sign', [-1, 1])
def test_final_yaw_only_gets_priority_after_five_frames_on_same_side(mode, sign):
    target = dict(TARGET, x_tolerance_m=.001, yaw_tolerance_deg=.2)
    yaw_target = target['yaw_deg']
    near = dict(target, x_m=target['x_m'] + .000487, z_m=target['z_m'] + .005002,
                yaw_deg=yaw_target + sign * .43, yaw_correction_active=True)
    near['recent_x_m'] = (near['x_m'],) * 5

    for samples in ((.1, .45, .43, .1, .48), (-.4, .45, .43, .4, .48)):
        spiked = dict(near, recent_yaw_deg=tuple(yaw_target + sign * value for value in samples))
        proposal = propose(target, spiked, marker_target_mode=mode)
        assert proposal.v_mps > 0. and proposal.yaw_component_rps == 0.

    steady = dict(near, recent_yaw_deg=tuple(yaw_target + sign * value for value in (.42, .45, .43, .4, .48)))
    proposal = propose(target, steady, marker_target_mode=mode)
    assert proposal.v_mps == .001875 and proposal.x_component_rps == 0.
    assert proposal.w_rps == pytest.approx(-sign * .18 * radians(.43))

    final_depth = dict(steady, z_m=target['z_m'] + .00089)
    stopped = propose(target, final_depth, marker_target_mode=mode)
    assert stopped.reason == 'AT_DEPTH_BUT_MISALIGNED'
    assert stopped.v_mps == stopped.w_rps == 0.


@pytest.mark.parametrize('mode', ['marker', 'marker_charge_creep'])
@pytest.mark.parametrize('dz', [.008, .028])
def test_tight_angle_does_not_turn_on_large_spread_within_five_same_side_frames(mode, dz):
    target = dict(TARGET, x_tolerance_m=.001, yaw_tolerance_deg=.2)
    measurement = dict(target, x_m=target['x_m'] + .00055, z_m=target['z_m'] + dz,
                       yaw_deg=target['yaw_deg'] - .31,
                       recent_yaw_deg=tuple(target['yaw_deg'] + d for d in (-.21, -.39, -.29, -.36, -.31)))
    measurement['recent_x_m'] = (measurement['x_m'],) * 5
    proposal = propose(target, measurement, marker_target_mode=mode)
    assert proposal.reason == 'FORWARD_CREEP_YAW_UNSTABLE'
    assert proposal.v_mps > 0. and proposal.w_rps == 0.


def test_tight_confirmation_does_not_activate_a_new_turn_before_final_crawl():
    target = dict(TARGET, x_tolerance_m=.001, yaw_tolerance_deg=.2)
    yaw = target['yaw_deg'] - .24
    measurement = dict(target, x_m=target['x_m'] + .0005, z_m=target['z_m'] + .035, yaw_deg=yaw,
                       recent_yaw_deg=(yaw,) * 5, recent_x_m=(target['x_m'] + .0005,) * 5)
    proposal = propose(target, measurement, marker_target_mode='marker_charge_creep')
    assert proposal.v_mps > 0. and proposal.w_rps == 0.


def test_near_crawl_remains_capped_while_correcting_x_or_yaw():
    x_bad = propose(TARGET, {'x_m':-.0014,'z_m':.350,'yaw_deg':.6})
    yaw_bad = propose(TARGET, {'x_m':-.002,'z_m':.350,'yaw_deg':1.6})
    for p in (x_bad, yaw_bad):
        assert p.reason == 'FORWARD_CREEP'
        assert p.v_mps == 0.001875


def test_final_speed_up_not_applied_if_yaw_unreliable():
    p=propose(TARGET, {'x_m':-.002,'z_m':.350,'yaw_deg':.6,
                       'angle_reliable':False})
    assert p.reason == 'WAIT_RELIABLE_YAW_NEAR_DOCK'
    assert p.v_mps == 0.0


def test_speed_remains_capped_through_near_approach_and_stops_at_target():
    outside=propose(TARGET, {'x_m':-.002,'z_m':.352,'yaw_deg':.6})
    assert outside.v_mps == 0.001875  # 7 mm remaining
    inside=propose(TARGET, {'x_m':-.002,'z_m':.3465,'yaw_deg':.6})
    assert inside.v_mps == 0.001875  # 1.5 mm remaining
    target=propose(TARGET,dict(TARGET))
    assert target.at_target and target.v_mps == 0.0
    past=propose(TARGET, {'x_m':-.002,'z_m':.343,'yaw_deg':.6})
    assert past.reason == 'TARGET_DEPTH_OVERSHOOT' and past.v_mps == 0.0

def test_does_not_reverse_or_rotate_against_fixture():
    p=propose(TARGET, {'x_m':.006,'z_m':.344,'yaw_deg':2})
    assert p.v_mps == 0.0 and p.w_rps == 0.0
    assert p.reason == 'TARGET_DEPTH_OVERSHOOT'

def test_at_depth_misaligned_stops():
    p=propose(TARGET, {'x_m':.002,'z_m':.345,'yaw_deg':1})
    assert p.v_mps == p.w_rps == 0
    assert p.reason == 'AT_DEPTH_BUT_MISALIGNED'

def test_long_range_and_initial_misalignment_do_not_gate_start():
    far = propose(TARGET, {'x_m': -.003, 'z_m': 1.15, 'yaw_deg': 0.5})
    assert far.reason == 'FORWARD_CREEP' and far.v_mps == 0.0625
    misaligned = propose(TARGET, {'x_m': .040, 'z_m': .75, 'yaw_deg': 9.0})
    assert misaligned.reason == 'FORWARD_CREEP' and 0 < misaligned.v_mps <= .010
    assert abs(misaligned.w_rps) <= radians(1)


def test_coarse_distant_yaw_is_display_only_not_a_steering_command():
    p = propose(TARGET, {'x_m': -.003, 'z_m': 1.15, 'yaw_deg': 44,
                         'angle_reliable': False})
    assert p.v_mps == .0625
    assert p.w_rps == 0.0 and p.yaw_component_rps == 0.0
    close = propose(TARGET, {'x_m': -.003, 'z_m': .345, 'yaw_deg': .5,
                             'angle_reliable': False})
    assert close.at_target is False

def test_tag_loss_or_bad_sign_refuses_movement():
    assert propose(TARGET,None).v_mps==0
    assert propose(TARGET,dict(TARGET),x_steering_sign=0).reason=='STEERING_UNCALIBRATED'

def test_y_is_irrelevant():
    m=dict(TARGET,y_m=25)
    assert propose(TARGET,m).at_target


def test_precision_standoff_500mm_is_slowed_below_max_speed():
    p = propose(TARGET, {'x_m': -.0018, 'z_m': .500, 'yaw_deg': .6})
    assert p.reason == 'FORWARD_CREEP'
    assert p.v_mps == 0.025
    assert p.w_rps != 0.0


def test_midrange_approach_is_bounded_before_close_dock():
    p = propose(TARGET, {'x_m': -.002, 'z_m': .420, 'yaw_deg': .6})
    assert p.v_mps == 0.025
    p = propose(TARGET, {'x_m': -.002, 'z_m': .380, 'yaw_deg': .6})
    assert p.v_mps == 0.0125


def test_large_x_error_slows_even_when_far():
    p = propose(TARGET, {'x_m': .010, 'z_m': .500, 'yaw_deg': .6})
    assert p.v_mps == 0.010
    assert p.w_rps != 0.0


def test_last_five_mm_allows_1p5mm_x_while_preserving_other_gates():
    inside = propose(TARGET, {'x_m': TARGET['x_m'] + .0014,
                              'z_m': TARGET['z_m'] + .005,
                              'yaw_deg': TARGET['yaw_deg'] + .2})
    assert inside.v_mps == .001875
    at_target = propose(TARGET, {'x_m': TARGET['x_m'] + .0014,
                                  'z_m': TARGET['z_m'] + .0005,
                                  'yaw_deg': TARGET['yaw_deg'] + .2})
    assert at_target.at_target
    outside = propose(TARGET, {'x_m': TARGET['x_m'] + .0016,
                                'z_m': TARGET['z_m'] + .005,
                                'yaw_deg': TARGET['yaw_deg'] + .2})
    assert not outside.at_target and outside.v_mps == .001875

def test_original_marker_approach_speed_preserved():
    # Modes 2/3 use the original shared approach policy, without early-speed caps.
    measurement = {'x_m': .008, 'z_m': .600, 'yaw_deg': 3.0}
    proposal = propose(TARGET, measurement)
    assert proposal.reason == 'FORWARD_CREEP'
    assert proposal.v_mps == .010  # original large-X / large-yaw deceleration
    assert abs(proposal.w_rps) <= radians(1.0)
