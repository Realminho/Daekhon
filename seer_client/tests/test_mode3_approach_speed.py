"""Mode3 final settings cap the near crawl without an alignment speed jump."""
import pytest

from seer_client.marker_creep import propose

TARGET = dict(x_m=.00828, z_m=.12638, yaw_deg=0.)


def mode3(target, sample):
    return propose(target, sample, marker_target_mode='marker_charge_creep')


@pytest.mark.parametrize('remaining,speed', [
    (.600, .0625),
    (.080, .025),
    (.045, .0125),
    (.01825, .005),
    (.009, .001875),
])
def test_modes_two_and_three_share_approach_speeds(remaining, speed):
    sample = dict(TARGET, z_m=TARGET['z_m']+remaining, angle_reliable=True, yaw_usable=True)
    assert propose(TARGET, sample) == mode3(TARGET, sample)
    assert mode3(TARGET, sample).v_mps == pytest.approx(speed)


def test_screenshot_eighteen_mm_approach_has_identical_motion():
    sample = dict(x_m=.00764, z_m=.14463, yaw_deg=.08, angle_reliable=True, yaw_usable=True)
    aligned = mode3(TARGET, sample)
    assert aligned == propose(TARGET, sample)
    assert aligned.v_mps == pytest.approx(.005)


@pytest.mark.parametrize('configured', [.0005, .005, .008, .010])
def test_final_setting_is_cap_without_near_acceleration(configured):
    target = dict(TARGET, final_approach_speed_mps=configured)
    sample = dict(TARGET, z_m=TARGET['z_m']+.005, angle_reliable=True, yaw_usable=True)
    assert mode3(target, sample).v_mps == pytest.approx(min(configured, .001875))


def test_large_pose_error_retains_existing_reduced_speed_cap():
    sample = dict(TARGET, x_m=TARGET['x_m']+.020, z_m=1., yaw_deg=8., angle_reliable=True)
    assert mode3(TARGET, sample).v_mps == propose(TARGET, sample).v_mps == .010


def test_final_near_conflict_keeps_existing_creep_cap():
    sample = dict(TARGET, x_m=TARGET['x_m']+.004, z_m=TARGET['z_m']+.015,
                  yaw_deg=-2., angle_reliable=True, yaw_correction_active=True)
    old = propose(TARGET, sample)
    new = mode3(TARGET, sample)
    assert 'PRIORITY' in new.reason
    assert new.v_mps == old.v_mps == .002


@pytest.mark.parametrize('sample,reason', [
    (None, 'MARKER_LOST'),
    (dict(TARGET), 'POSE_IN_TOLERANCE'),
    (dict(TARGET, z_m=TARGET['z_m']-.003), 'TARGET_DEPTH_OVERSHOOT'),
    (dict(TARGET, z_m=TARGET['z_m']+.005, angle_reliable=False), 'WAIT_RELIABLE_YAW_NEAR_DOCK'),
])
def test_missing_uncertain_complete_or_overshot_pose_still_stops(sample, reason):
    result = mode3(TARGET, sample)
    assert result.reason == reason
    assert result.v_mps == result.w_rps == 0.
