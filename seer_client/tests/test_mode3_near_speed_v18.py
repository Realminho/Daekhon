"""Mode3 visual approach never accelerates after the 12 mm near boundary.

These are optical proposal/history tests only; no camera, motor or network is
opened. Post-PASS DO2 contact insertion is a separate controller.
"""
import pytest

from seer_client.marker_creep import (
    propose, Mode3NearApproachSpeedGuard, NearDockConflictGuard,
)


TARGET = dict(x_m=.00828, z_m=.12638, yaw_deg=0.)
NEAR_CAP = .001875


def sample(dz_mm, *, dx_mm=0., yaw_deg=0., **extra):
    return dict(x_m=TARGET['x_m'] + dx_mm / 1000.,
                z_m=TARGET['z_m'] + dz_mm / 1000., yaw_deg=yaw_deg,
                angle_reliable=True, yaw_usable=True, **extra)


def mode3(target, measurement):
    return propose(target, measurement, marker_target_mode='marker_charge_creep')


@pytest.mark.parametrize('configured', [.003, .005, .010])
@pytest.mark.parametrize('dz_mm', [1.1, 2., 3.34, 5., 6., 8., 11.9, 12.])
@pytest.mark.parametrize('dx_mm,yaw_deg', [(0., 0.), (1.6, .2), (.5, 1.2), (5.5, 2.)])
def test_mode3_aligned_or_steering_near_pose_never_jumps_to_final_setting(configured, dz_mm, dx_mm, yaw_deg):
    target = dict(TARGET, final_approach_speed_mps=configured)
    result = mode3(target, sample(dz_mm, dx_mm=dx_mm, yaw_deg=yaw_deg))
    assert not result.at_target and result.reason.startswith('FORWARD_CREEP')
    assert 0. < result.v_mps <= NEAR_CAP + 1e-12


@pytest.mark.parametrize('dz_mm', [1.1, 5., 8., 12.])
@pytest.mark.parametrize('dx_mm,yaw_deg', [(0., 0.), (1.6, .2), (.5, 1.2)])
def test_slower_final_setting_is_respected_everywhere_in_mode3_near_zone(dz_mm, dx_mm, yaw_deg):
    target = dict(TARGET, final_approach_speed_mps=.001)
    result = mode3(target, sample(dz_mm, dx_mm=dx_mm, yaw_deg=yaw_deg))
    assert 0. < result.v_mps <= .001 + 1e-12


@pytest.mark.parametrize('configured', [.0005, .001, .003, .005, .010])
def test_mode2_near_speed_matches_mode3_with_the_same_user_setting(configured):
    target = dict(TARGET, final_approach_speed_mps=configured)
    result = propose(target, sample(5.), marker_target_mode='marker')
    assert result.v_mps == pytest.approx(min(NEAR_CAP, configured))
    assert result == mode3(target, sample(5.))
    unaligned = propose(target, sample(5., dx_mm=1.6), marker_target_mode='marker')
    assert unaligned == mode3(target, sample(5., dx_mm=1.6))


@pytest.mark.parametrize('measurement,reason,at_target', [
    (dict(TARGET), 'POSE_IN_TOLERANCE', True),
    (sample(-2.), 'TARGET_DEPTH_OVERSHOOT', False),
    (sample(.5, dx_mm=3.), 'AT_DEPTH_BUT_MISALIGNED', False),
    (None, 'MARKER_LOST', False),
    ({}, 'MARKER_INVALID', False),
    (dict(TARGET, z_m=float('nan')), 'MARKER_NONFINITE', False),
    (dict(sample(5.), angle_reliable=False), 'WAIT_RELIABLE_YAW_NEAR_DOCK', False),
    (sample(3.34, dx_mm=-1.55, yaw_deg=1.7), 'NEAR_TARGET_NO_ROOM_FOR_CONFLICT', False),
])
def test_mode3_near_speed_change_preserves_completion_and_stop_gates(measurement, reason, at_target):
    result = mode3(dict(TARGET, final_approach_speed_mps=.010), measurement)
    assert result.reason == reason and result.at_target is at_target
    assert result.v_mps == result.w_rps == 0.


def test_raw_conflict_divergence_stop_is_still_authoritative():
    target = dict(TARGET, final_approach_speed_mps=.010)
    guard = NearDockConflictGuard()
    first = sample(10., dx_mm=3., yaw_deg=-1.2)
    initial = mode3(target, first)
    assert initial.reason == 'FORWARD_CREEP_X_PRIORITY'
    assert guard.observe(0., target, first, initial) == 'MONITORING_PRIORITY'
    # The real steering hysteresis carries the chosen axis into the next
    # frame; otherwise a floating-point tie can legitimately change priority.
    worsened = sample(9., dx_mm=3., yaw_deg=-2., steering_priority_hint='X')
    assert guard.observe(1.6, target, worsened, mode3(target, worsened)) == 'NEAR_CONFLICT_DIVERGING_STOP'


@pytest.mark.parametrize('history', [
    [sample(8., dx_mm=1.6), sample(5.)],
    [sample(600.), sample(80.), sample(18.), sample(11., dx_mm=1.6), sample(5.)],
])
def test_direct_near_start_and_far_approach_end_with_the_same_latched_cap(history):
    target = dict(TARGET, final_approach_speed_mps=.010)
    guard = Mode3NearApproachSpeedGuard(target)
    for measurement in history:
        guard.observe(measurement)
        result = mode3(target, measurement)
        command = guard.limit_speed(result.v_mps)
        if guard.active:
            assert command <= NEAR_CAP + 1e-12
    assert guard.active and guard.cap_mps == pytest.approx(NEAR_CAP)
    assert command == pytest.approx(NEAR_CAP)


def test_near_latch_survives_optical_jitter_loss_reacquisition_and_stale_smoother():
    guard = Mode3NearApproachSpeedGuard(TARGET)
    assert not guard.active
    guard.observe(sample(50.))
    assert not guard.active and guard.limit_speed(.0125) == .0125
    guard.observe(sample(12.))
    assert guard.active
    for measurement in (sample(12.2), sample(11.8), None, {},
                        dict(TARGET, z_m=float('nan')), sample(60.), sample(5.)):
        guard.observe(measurement)
        assert guard.active
        # A previous far proposal or smoother tail cannot restore a fast value
        # once this action has reached the fixture's near zone.
        assert guard.limit_speed(.020) == pytest.approx(NEAR_CAP)
    assert guard.limit_speed(0.) == 0.
    assert guard.limit_speed(-.001) == -.001


def test_only_a_new_action_guard_resets_near_history():
    previous = Mode3NearApproachSpeedGuard(TARGET)
    previous.observe(sample(5.))
    previous.observe(None)
    assert previous.active and previous.limit_speed(.050) == pytest.approx(NEAR_CAP)
    new_action = Mode3NearApproachSpeedGuard(TARGET)
    new_action.observe(sample(600.))
    assert not new_action.active and new_action.limit_speed(.050) == .050


def test_latched_cap_respects_slower_configuration_and_leaves_stop_zero_unchanged():
    guard = Mode3NearApproachSpeedGuard(dict(TARGET, final_approach_speed_mps=.001))
    guard.observe(sample(8.))
    assert guard.active and guard.cap_mps == pytest.approx(.001)
    assert guard.limit_speed(.020) == pytest.approx(.001)
    assert guard.limit_speed(.0005) == .0005
    assert guard.limit_speed(0.) == 0.


@pytest.mark.parametrize('invalid', [None, {}, dict(TARGET, z_m=float('nan')),
                                    dict(TARGET, x_m=float('inf'))])
def test_invalid_initial_measurement_does_not_fake_a_near_pose(invalid):
    guard = Mode3NearApproachSpeedGuard(TARGET)
    guard.observe(invalid)
    assert not guard.active
