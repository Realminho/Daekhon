from __future__ import annotations

import json
import math
from pathlib import Path
from unittest.mock import patch

from seer_docking.controller import DockPhase
from seer_docking.model import DockParams
from seer_docking.visual_servo import CameraVisualServoController, VisualDockObservation

ROOT = Path(__file__).resolve().parents[1]


def make_obs(*, depth=0.95, wall=1.20, lateral=0.0, yaw_deg=0.0, camera_x_m=0.0, v=0.0, omega=0.0):
    fx = 600.0
    du = camera_x_m * fx / max(depth, 1e-6)
    return VisualDockObservation(
        base_distance_m=wall,
        goal_distance_m=0.93,
        du_px=du,
        target_du_px=0.0,
        marker_pitch_rad=0.0,
        target_pitch_rad=0.0,
        fx_px=fx,
        tag_depth_m=depth,
        wall_distance_m=wall,
        v=v,
        omega=omega,
        visible=True,
        angle_reliable=True,
        fov_margin_normalized=0.0,
        fused_lateral_m=lateral,
        fused_yaw_rad=math.radians(yaw_deg),
    )


def controller():
    cfg = json.loads((ROOT / 'config' / 'docking.json').read_text(encoding='utf-8'))
    c = CameraVisualServoController(DockParams(**cfg['dock_params']), **cfg['visual_servo'], camera_forward_m=0.375)
    c._coarse_yaw_verified = True
    c._precision_axis_refreshed = True
    c._centerline_verified = True
    c.phase = DockPhase.STRAIGHT_APPROACH
    return c, cfg


def call(c, t, o):
    with patch('seer_docking.visual_servo.time.monotonic', return_value=t):
        return c.command(o)


def acquire_rc_then_yaw(c, *, t=1.0):
    aligned = make_obs(lateral=0.00005, yaw_deg=0.02, camera_x_m=0.006)
    # RC first.  Camera error must not prevent the hand-off to exact yaw.
    for _ in range(c.final_rc_lock_stable_steps + 3):
        call(c, t, aligned)
        t += 0.05
        if c.phase == DockPhase.PRECISION_YAW_ALIGN:
            break
    assert c.phase == DockPhase.PRECISION_YAW_ALIGN
    assert c.final_rc_locked

    call(c, t, aligned)
    t += 0.05
    assert c.phase == DockPhase.PRECISION_YAW_HOLD
    hold_start = t - 0.05
    for dt in (0.10, 0.20, c.precision_yaw_hold_s + 0.08):
        call(c, hold_start + dt, aligned)
    assert c.phase == DockPhase.FINAL_STRAIGHT_APPROACH
    assert c.final_yaw_zero_locked
    assert c.straight_axis_latched
    return t + c.precision_yaw_hold_s + 0.10


def test_config_uses_axis_yaw_straight_and_freezes_world_axis():
    c, cfg = controller()
    world = cfg['pose_fusion']['seer_localization']['world_axis_lock']
    assert cfg['visual_servo']['axis_yaw_straight_final_enabled'] is True
    assert cfg['visual_servo']['forward_coupled_alignment_enabled'] is False
    assert cfg['visual_servo']['final_axis_sync_after_yaw_enabled'] is False
    assert world['near_axis_refresh_required'] is False
    assert world['continuous_axis_observation_enabled'] is False
    assert c.axis_yaw_straight_final_enabled is True


def test_rc_is_captured_before_precision_yaw_even_with_large_camera_residual():
    c, _ = controller()
    t = 1.0
    o = make_obs(lateral=0.00005, yaw_deg=0.02, camera_x_m=0.025)
    for _ in range(c.final_rc_lock_stable_steps + 3):
        cmd = call(c, t, o)
        t += 0.05
        if c.phase == DockPhase.PRECISION_YAW_ALIGN:
            break
    assert c.phase == DockPhase.PRECISION_YAW_ALIGN
    assert c.final_rc_locked
    assert cmd.v == 0.0


def test_camera_has_zero_steering_authority_on_final_straight():
    c1, _ = controller()
    c2, _ = controller()
    t1 = acquire_rc_then_yaw(c1, t=2.0)
    t2 = acquire_rc_then_yaw(c2, t=2.0)
    left = make_obs(wall=1.10, lateral=0.00005, yaw_deg=0.20, camera_x_m=-0.020)
    right = make_obs(wall=1.10, lateral=0.00005, yaw_deg=0.20, camera_x_m=+0.020)
    cmd1 = call(c1, t1, left)
    cmd2 = call(c2, t2, right)
    assert c1.phase == DockPhase.FINAL_STRAIGHT_APPROACH
    assert c2.phase == DockPhase.FINAL_STRAIGHT_APPROACH
    assert cmd1.v > 0.0 and cmd2.v > 0.0
    assert math.isclose(cmd1.omega, cmd2.omega, rel_tol=0, abs_tol=1e-12)


def test_small_persistent_yaw_error_keeps_forward_motion_with_only_weak_heading_hold():
    c, _ = controller()
    t = acquire_rc_then_yaw(c, t=3.0)
    cmd = None
    # The final straight uses the verification-window median so a one-frame
    # sign twitch cannot steer the chassis. Feed a persistent drift instead.
    for i in range(c.verification_window + 2):
        cmd = call(c, t + 0.05 * i, make_obs(wall=1.10, lateral=0.00005, yaw_deg=0.30, camera_x_m=0.012))
    assert cmd is not None
    assert c.phase == DockPhase.FINAL_STRAIGHT_APPROACH
    assert cmd.v > 0.0
    assert 0.0 < abs(cmd.omega) <= c.final_straight_heading_hold_limit_rps + 1e-12


def test_final_straight_ignores_small_left_right_yaw_jitter_and_moves_faster():
    c, cfg = controller()
    t = acquire_rc_then_yaw(c, t=3.5)
    assert cfg['dock_params']['max_final_linear_mps'] == 0.075
    assert cfg['visual_servo']['final_straight_max_linear_mps'] == 0.07
    assert cfg['visual_servo']['final_straight_range_speed_gain'] == 0.75
    assert cfg['visual_servo']['final_straight_heading_deadband_deg'] == 0.18
    assert cfg['visual_servo']['final_straight_heading_hold_limit_rps'] == 0.0009
    commands = []
    for i, yaw_deg in enumerate((0.14, -0.14, 0.16, -0.16, 0.12, -0.12, 0.15, -0.15)):
        cmd = call(c, t + 0.05 * i, make_obs(wall=1.10, lateral=0.00005, yaw_deg=yaw_deg, camera_x_m=(-1)**i * 0.02))
        commands.append(cmd)
    assert all(cmd.v >= 0.065 for cmd in commands)
    assert all(abs(cmd.omega) <= 1e-12 for cmd in commands)


def test_large_persistent_yaw_drift_stops_and_realigns_in_place_instead_of_curving():
    c, _ = controller()
    t = acquire_rc_then_yaw(c, t=4.0)
    cmd = None
    for i in range(c.verification_window + 2):
        cmd = call(c, t + 0.05 * i, make_obs(wall=1.10, lateral=0.00005, yaw_deg=1.0, camera_x_m=0.0))
        if c.phase == DockPhase.PRECISION_YAW_ALIGN:
            break
    assert cmd is not None
    assert cmd.v == 0.0 and cmd.omega == 0.0
    assert c.phase == DockPhase.PRECISION_YAW_ALIGN


def test_persistent_rc_drift_stops_then_recaptures_instead_of_camera_curve():
    c, _ = controller()
    t = acquire_rc_then_yaw(c, t=5.0)
    bad = make_obs(wall=1.10, lateral=0.006, yaw_deg=0.02, camera_x_m=-0.020)
    cmd = None
    for i in range(c.final_straight_rc_realign_steps):
        cmd = call(c, t + 0.05 * i, bad)
    assert cmd is not None
    assert cmd.v == 0.0 and cmd.omega == 0.0
    assert c.phase == DockPhase.STRAIGHT_APPROACH
    assert not c.final_rc_locked


def test_short_fov_reserved_intercept_does_not_immediately_bounce_back_to_turn():
    c, _ = controller()
    c._coarse_yaw_verified = False
    c._precision_axis_refreshed = False
    c._centerline_verified = False
    o = make_obs(depth=1.0, wall=1.14, lateral=-0.0057, yaw_deg=-20.85, camera_x_m=-0.40)
    c.phase = DockPhase.CENTERLINE_TURN
    assert c.latch_centerline_current_heading(o)
    assert c.phase == DockPhase.CENTERLINE_DRIVE
    cmd = call(c, 10.0, o)
    # Regression for 2026-09-21 attempt #2: a valid ~2 cm intercept used to be
    # invalidated in the same frame and bounced back to CENTERLINE_TURN.
    assert c.phase == DockPhase.CENTERLINE_DRIVE
    assert cmd.v > 0.0
