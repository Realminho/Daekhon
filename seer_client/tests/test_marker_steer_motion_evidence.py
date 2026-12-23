"""Raw-X steering guard: reject false positives, retain actual-reversal stops."""
from pathlib import Path
from seer_client.marker_creep import SteeringTrendVerifier

ROOT=Path(__file__).resolve().parents[1]/'src/seer_client'


def obs(guard, t, x, sent=-.005, measured=-.004, requested=-.005,
        z=.1, yaw=0):
    return guard.observe(t, x, z, requested, yaw,
                         sent_w_rps=sent, measured_w_rps=measured)


def test_no_polarity_failure_when_unsent_or_stationary():
    g=SteeringTrendVerifier()
    for i in range(30):
        assert obs(g,i*.1,.005+i*.002,sent=0).startswith('WAIT_SENT')
        assert obs(g,i*.1,.005+i*.002,measured=0)=='WAIT_ACTUAL_ROTATION'
        assert g.diverging_windows==0


def test_short_camera_x_spike_does_not_trigger_fault():
    g=SteeringTrendVerifier()
    states=[]
    for i in range(35):
        x=.007 + (.015 if i==12 else 0)  # single-frame AprilTag corner jump
        states.append(obs(g,i*.1,x))
    assert 'X_DIVERGING_STOP_CHECK_STEERING_SIGN' not in states
    assert g.diverging_windows==0


def test_two_independent_windows_of_actual_divergence_stop():
    g=SteeringTrendVerifier()
    states=[obs(g,i*.1,.007+.001*i) for i in range(25)]
    assert 'X_TREND_CONFIRMING_DIVERGENCE' in states
    assert 'X_DIVERGING_STOP_CHECK_STEERING_SIGN' in states
    assert g.delta_x_mm >= 4


def test_sustained_reverse_angular_feedback_stops_but_one_sample_does_not():
    g=SteeringTrendVerifier()
    assert obs(g,0,.008,measured=.005)=='CHECKING_ROTATION_FEEDBACK'
    assert obs(g,.15,.008,measured=-.004)=='OBSERVING_ACTUAL_X_TREND'
    assert obs(g,.2,.008,measured=.005)=='CHECKING_ROTATION_FEEDBACK'
    for i in range(1,9):
        state=obs(g,.2+i*.1,.008,measured=.005)
    assert state=='ROTATION_FEEDBACK_OPPOSITE_STOP'


def test_requested_yaw_dominated_or_near_target_does_not_claim_reversal():
    g=SteeringTrendVerifier()
    assert obs(g,0,.005,yaw=-.004)=='INSUFFICIENT_STEER_EVIDENCE'
    assert obs(g,0,.005,z=.023)=='INSUFFICIENT_STEER_EVIDENCE'


def test_runtime_supplies_sent_and_measured_commands_not_just_proposal():
    src=(ROOT/'docking_action.py').read_text(encoding='utf-8')
    assert 'sent_w_rps=last_live_sent_cmd.omega' in src
    assert 'measured_w_rps=last_w' in src
    assert 'X_DIVERGING_STOP_CHECK_STEERING_SIGN' in src
    assert 'ROTATION_FEEDBACK_OPPOSITE_STOP' in src
    assert 'raw PnP lateral error diverged; STOP and verify rotation polarity' not in src
