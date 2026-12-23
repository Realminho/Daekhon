"""No-motor unit tests for conflict arbitration and the 1-degree yaw latch."""
from math import radians
from seer_client.marker_creep import (
    propose, NearDockYawHysteresis, NearDockConflictGuard,
)
from seer_client.marker_target import evaluate

TARGET = {'x_m': 0.00068, 'z_m': .1504, 'yaw_deg': .0}


def sample(dx_mm, dz_mm, yaw_deg):
    return dict(x_m=TARGET['x_m']+dx_mm/1000,
                z_m=TARGET['z_m']+dz_mm/1000,
                yaw_deg=yaw_deg, angle_reliable=True, yaw_usable=True)


def test_actual_error_from_screen_19mm_stays_moving_in_x_direction():
    latch=NearDockYawHysteresis()
    m=latch.prepare(TARGET, sample(-1.91, 19.36, 1.01))
    p=propose(TARGET,m)
    assert 0 < p.v_mps <= .005
    assert p.w_rps != 0
    assert p.yaw_component_rps == 0.0  # 1.01-degree wobble suppressed
    assert p.reason == 'FORWARD_CREEP'
    assert abs(p.w_rps) <= radians(1)


def test_opposite_commands_choose_yaw_if_yaw_excess_is_larger():
    # Negative x and positive yaw yield opposite steering signs for both -1 signs.
    m=sample(-1.6, 17, 3.0)
    m['yaw_correction_active']=True
    p=propose(TARGET,m)
    assert p.reason=='FORWARD_CREEP_YAW_PRIORITY'
    assert 0 < p.v_mps <= .002
    assert p.x_component_rps == 0
    assert p.w_rps == p.yaw_component_rps


def test_final_4mm_conflict_does_not_push_against_fixture():
    m=sample(-4, 3.1, 3)
    m['yaw_correction_active']=True
    p=propose(TARGET,m)
    assert p.reason == 'NEAR_TARGET_NO_ROOM_FOR_CONFLICT'
    assert p.v_mps == p.w_rps == 0


def test_latch_prevents_yaw_chatter_at_one_degree():
    latch=NearDockYawHysteresis()
    for yaw in (1.02, 0.98, 1.05, 0.99):
        m=latch.prepare(TARGET, sample(-2, 18, yaw))
        assert not m['yaw_correction_active']
        assert propose(TARGET,m).yaw_component_rps == 0
    assert latch.prepare(TARGET, sample(-2, 18, 1.13))['yaw_correction_active']
    assert latch.prepare(TARGET, sample(-2, 18, 1.01))['yaw_correction_active']
    assert latch.prepare(TARGET, sample(-2, 18, .90))['yaw_correction_active']
    assert not latch.prepare(TARGET, sample(-2, 18, .84))['yaw_correction_active']


def test_latch_reset_on_loss_then_reacquire():
    latch=NearDockYawHysteresis()
    latch.prepare(TARGET,sample(0,20,2.0))
    assert latch.active
    assert latch.prepare(TARGET,None) is None
    assert not latch.active


def test_raw_terminal_gate_is_not_relaxed_by_hysteresis():
    s=sample(0.3, .3, 1.05)
    gate=evaluate(TARGET,x_m=s['x_m'],z_m=s['z_m'],yaw_deg=s['yaw_deg'],
                  tag_valid=True,source='ARUCO_PNP')
    assert not gate['ok']


def test_near_conflict_guard_stops_sustained_uncompensated_yaw_divergence():
    guard=NearDockConflictGuard()
    p=propose(TARGET,{**sample(-3,17,2),'yaw_correction_active':True})
    assert p.reason=='FORWARD_CREEP_X_PRIORITY'
    assert guard.observe(0,TARGET,sample(-3,17,2),p)=='MONITORING_PRIORITY'
    assert guard.observe(.7,TARGET,sample(-2.9,16,2.4),p)=='MONITORING_PRIORITY'
    assert guard.observe(1.6,TARGET,sample(-2.9,15,2.8),p)=='NEAR_CONFLICT_DIVERGING_STOP'


def test_near_conflict_guard_does_not_stop_normal_convergence():
    guard=NearDockConflictGuard()
    p=propose(TARGET,{**sample(-3,17,2),'yaw_correction_active':True})
    guard.observe(0,TARGET,sample(-3,17,2),p)
    assert guard.observe(1.6,TARGET,sample(-1.8,15,2.2),p)=='PRIORITY_MONITOR_OK'


def test_new_x_tolerance_avoids_unnecessary_conflict_near_1p5mm():
    s = sample(-1.4, 17, 3.0)
    s["yaw_correction_active"] = True
    proposal = propose(TARGET, s)
    assert proposal.reason != "FORWARD_CREEP_X_PRIORITY"
    assert proposal.reason != "FORWARD_CREEP_YAW_PRIORITY"
