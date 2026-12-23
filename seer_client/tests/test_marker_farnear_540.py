"""Far/near PnP optical marker steering contract without live motor commands."""
from math import radians
from seer_client.marker_creep import propose
from seer_client.marker_target import PnpCreepStabilizer, evaluate

TARGET = {"x_m": 0.0, "z_m": .15, "yaw_deg": 0.0}


def stable(z_m, *, x_m=.012, yaw_deg=6.0, reliable=False):
    f=PnpCreepStabilizer()
    result=None
    for i in range(5):
        result=f.update(100+i*.04,{"x_m":x_m+i*.0001,"y_m":0.0,
                                    "z_m":z_m+i*.0002,"yaw_deg":yaw_deg+i*.1,
                                    "angle_reliable":reliable})
    assert result is not None
    return result


def test_far_stage_steers_using_both_x_and_provisional_yaw():
    m=stable(1.15, x_m=.012, yaw_deg=6.0)
    assert m["control_stage"]=="APPROACH_XZ_YAW"
    assert m["yaw_provisional"] and m["yaw_usable"]
    out=propose(TARGET,m)
    assert out.reason == "FORWARD_CREEP"
    assert out.v_mps > 0
    assert out.x_component_rps != 0.0
    assert out.yaw_component_rps != 0.0
    assert abs(out.w_rps) <= radians(1.0)


def test_far_correction_without_distance_start_gate():
    m=stable(2.5,x_m=.012,yaw_deg=2.0)
    out=propose(TARGET,m)
    assert out.v_mps>0 and abs(out.w_rps)<=radians(1)
    assert out.reason != "START_TOO_FAR_FOR_CREEP"


def test_coarse_yaw_wobble_only_suppresses_angle_steering():
    f=PnpCreepStabilizer()
    m=None
    for i in range(5):
        m=f.update(100+i*.04,{"x_m":.006+i*.0001,"y_m":0.0,"z_m":1.0+i*.0001,
                               "yaw_deg":4.0+i*1.4,"angle_reliable":False})
    assert m is not None and not m["yaw_usable"]
    out=propose(TARGET,m)
    assert out.v_mps>0
    assert out.x_component_rps != 0.0
    assert out.yaw_component_rps == 0.0


def test_fine_stage_gain_and_slowing_540mm():
    far=stable(.65,x_m=.003,yaw_deg=1.1,reliable=True)
    near=stable(.45,x_m=.003,yaw_deg=1.1,reliable=True)
    assert far["control_stage"]=="APPROACH_XZ_YAW"
    assert near["control_stage"]=="PRECISION_XZ_YAW"
    a=propose(TARGET,far); b=propose(TARGET,near)
    assert 0 < a.v_mps <= .0625
    assert 0 < b.v_mps <= .025
    assert a.v_mps > b.v_mps
    assert abs(b.x_component_rps)>abs(a.x_component_rps)
    assert abs(b.yaw_component_rps)>abs(a.yaw_component_rps)


def test_close_unreliable_angle_never_completes_or_pushes_wall():
    m=stable(.165,x_m=.0001,yaw_deg=.01,reliable=False)
    out=propose(TARGET,m)
    assert out.v_mps == 0.0 and out.reason == "WAIT_RELIABLE_YAW_NEAR_DOCK"
    gate=evaluate(TARGET, x_m=0, z_m=.15, yaw_deg=0,
                  tag_valid=True,source="ARUCO_PNP",angle_reliable=False)
    assert not gate["ok"]


def test_hysteresis_avoids_switching_at_540mm():
    f=PnpCreepStabilizer()
    out=None
    for i in range(5):
        out=f.update(100+i*.04,{"x_m":0.003,"y_m":0.0,"z_m":.55,"yaw_deg":.5,
                                   "angle_reliable":True})
    assert out and out["control_stage"]=="APPROACH_XZ_YAW"
    for i in range(5,10):
        out=f.update(100+i*.04,{"x_m":.003,"y_m":0.0,"z_m":.535,"yaw_deg":.5,
                                   "angle_reliable":True})
    assert out and out["control_stage"]=="APPROACH_XZ_YAW"
    for i in range(10,16):
        out=f.update(100+i*.04,{"x_m":.003,"y_m":0.0,"z_m":.51,"yaw_deg":.5,
                                   "angle_reliable":True})
    assert out and out["control_stage"]=="PRECISION_XZ_YAW"
