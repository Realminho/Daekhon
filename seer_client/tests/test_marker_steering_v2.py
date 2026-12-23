"""Regression checks: supervised marker creep works without a steering verification gate."""
from pathlib import Path
from math import radians
from seer_client.marker_creep import propose, SteeringTrendVerifier

TARGET={'x_m':0.0,'z_m':0.345,'yaw_deg':0.0}


def test_marker_runtime_does_not_depend_on_snapshot_calibration():
    source=(Path(__file__).resolve().parents[1]/'src/seer_client/docking_action.py').read_text(encoding='utf-8')
    assert 'read_steering_calibration' not in source
    assert 'marker_x_sign = -1.0' in source
    assert 'marker_yaw_sign = -1.0' in source
    assert 'X_DIVERGING_STOP_CHECK_STEERING_SIGN' in source


def test_webui_removed_two_snapshot_steering_gate():
    source=(Path(__file__).resolve().parents[1]/'src/seer_client/webui.py').read_text(encoding='utf-8')
    assert '/seer/docking/marker-steering/check' not in source
    assert '정답 마커 조향 방향 검증' not in source

def test_controller_combines_x_and_yaw_and_limits_speed():
    p=propose(TARGET,{'x_m':.004,'z_m':.40,'yaw_deg':1.2})
    assert p.v_mps>0 and p.v_mps <=.050 and -radians(1)<=p.w_rps<=radians(1)
    assert p.x_component_rps<0 and p.yaw_component_rps<0
    assert p.w_rps == max(-radians(1),min(radians(1),p.x_component_rps+p.yaw_component_rps))

def test_controller_opposite_yaw_lateral_near_fixture_prioritizes_larger_error():
    p=propose(TARGET,{'x_m':.004,'z_m':.354,'yaw_deg':-2.0,
                      'yaw_correction_active':True})
    assert p.reason=='FORWARD_CREEP_X_PRIORITY'
    assert 0 < p.v_mps <= .002
    assert p.w_rps==p.x_component_rps
    assert p.yaw_component_rps==0


def test_controller_calibrated_sign_inverts_respective_yaw():
    p1=propose(TARGET,{'x_m':0,'z_m':.4,'yaw_deg':2},yaw_steering_sign=-1)
    p2=propose(TARGET,{'x_m':0,'z_m':.4,'yaw_deg':2},yaw_steering_sign=1)
    assert p1.w_rps<0 and p2.w_rps>0

def test_pnp_divergence_requires_actual_motion_and_two_confirmed_windows():
    guard=SteeringTrendVerifier()
    assert guard.observe(0,.005,.10,-.004)=='WAIT_ACTUAL_MOTION_EVIDENCE'
    assert guard.observe(.1,.006,.10,-.004, sent_w_rps=-.004, measured_w_rps=0)=='WAIT_ACTUAL_ROTATION'
    # With real rotation and sustained median growth the action still stops.
    states=[]
    for i in range(21):
        states.append(guard.observe(i*.1, .006 + i*.0015, .10,
                     -.004, sent_w_rps=-.004, measured_w_rps=-.0035))
    assert 'X_TREND_CONFIRMING_DIVERGENCE' in states
    assert 'X_DIVERGING_STOP_CHECK_STEERING_SIGN' in states

def test_direction_trend_not_claimed_as_verified():
    guard=SteeringTrendVerifier()
    guard.observe(0,.008,.1,-.004)
    assert guard.observe(.8,.005,.09,-.004)=='WAIT_ACTUAL_MOTION_EVIDENCE'
    assert guard.observe(1.1,None,.09,-.004)=='WAIT_ACTUAL_MOTION_EVIDENCE'
