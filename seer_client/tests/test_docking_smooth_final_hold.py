from __future__ import annotations

import json
import math
from pathlib import Path
import unittest
from unittest.mock import patch

from seer_docking.controller import DockPhase
from seer_docking.model import DockParams
from seer_docking.visual_servo import CameraVisualServoController, VisualDockObservation


ROOT = Path(__file__).resolve().parents[1]


def obs(*, depth: float, distance: float = 0.95, lateral: float = 0.0, yaw_deg: float = 0.0,
        v: float = 0.0, omega: float = 0.0, du_px: float = 0.0,
        fov_margin_normalized: float = 0.0, wall_distance: float | None = None) -> VisualDockObservation:
    return VisualDockObservation(
        base_distance_m=distance,
        goal_distance_m=0.93,
        du_px=du_px,
        target_du_px=0.0,
        marker_pitch_rad=0.0,
        target_pitch_rad=0.0,
        fx_px=600.0,
        tag_depth_m=depth,
        wall_distance_m=wall_distance,
        v=v,
        omega=omega,
        visible=True,
        angle_reliable=True,
        fov_margin_normalized=fov_margin_normalized,
        fused_lateral_m=lateral,
        fused_yaw_rad=math.radians(yaw_deg),
    )


class SmoothFinalDockingTests(unittest.TestCase):
    def setUp(self) -> None:
        cfg = json.loads((ROOT / "config" / "docking.json").read_text(encoding="utf-8"))
        self.cfg = cfg
        params = DockParams(**cfg["dock_params"])
        self.controller = CameraVisualServoController(
            params,
            **cfg["visual_servo"],
            camera_forward_m=0.375,
        )

    def call_at(self, t: float, observation: VisualDockObservation):
        with patch("seer_docking.visual_servo.time.monotonic", return_value=t):
            return self.controller.command(observation)

    def verify_centerline(self, start: float = 0.0, *, yaw_deg: float = 2.0) -> float:
        # FIX9: reaching <=1 mm is only a candidate.  Stop, discard the old
        # verification history and require a short stationary fresh window
        # before yaw is allowed to start.
        stable = obs(depth=0.78, distance=1.18, lateral=0.0008, yaw_deg=yaw_deg)
        self.controller.phase = DockPhase.CENTERLINE_TURN
        self.call_at(start, stable)
        self.assertEqual(self.controller.phase, DockPhase.CENTERLINE_HOLD)
        self.assertFalse(self.controller.centerline_verified)
        t = start + 0.1
        for _ in range(max(self.controller.centerline_lock_stable_steps + 2, 8)):
            self.call_at(t, stable)
            if self.controller.phase == DockPhase.YAW_ALIGN:
                break
            t += 0.1
        self.assertEqual(self.controller.phase, DockPhase.YAW_ALIGN)
        self.assertTrue(self.controller.centerline_verified)
        return t

    def verify_yaw(self, start: float, *, yaw_deg: float = 0.1) -> float:
        """Complete only the coarse face-marker yaw and emulate fresh axis refresh."""
        aligned = obs(depth=0.78, distance=1.18, lateral=0.001, yaw_deg=yaw_deg)
        self.controller.phase = DockPhase.YAW_ALIGN
        t = start
        hold_started = None
        for _ in range(self.controller.verification_window + 3):
            self.call_at(t, aligned)
            if self.controller.phase == DockPhase.YAW_HOLD:
                hold_started = t
                break
            t += 0.1
        self.assertEqual(self.controller.phase, DockPhase.YAW_HOLD)
        self.assertIsNotNone(hold_started)
        assert hold_started is not None

        for offset in (0.1, 0.2):
            self.call_at(hold_started + offset, aligned)
        self.assertEqual(self.controller.phase, DockPhase.YAW_HOLD)
        t = hold_started + self.controller.coarse_yaw_hold_s + 0.05
        cmd = self.call_at(t, aligned)
        self.assertEqual(self.controller.phase, DockPhase.POST_YAW_AXIS_REFRESH)
        self.assertEqual((cmd.v, cmd.omega), (0.0, 0.0))
        self.assertTrue(self.controller._coarse_yaw_verified)
        self.assertFalse(self.controller.yaw_verified)
        self.assertFalse(self.controller.straight_axis_latched)

        # Emulate the live layer rebuilding the marker axis from the fresh
        # post-coarse-yaw RGB/LiDAR geometry.
        self.controller.notify_world_axis_refresh_for_straight()
        self.assertEqual(self.controller.phase, DockPhase.STRAIGHT_APPROACH)
        return t

    def verify_precision_yaw(self, start: float, *, yaw_deg: float = 0.1) -> float:
        """Reach the final straight latch using the configured final strategy."""
        aligned = obs(depth=0.70, distance=1.08, wall_distance=1.08, lateral=0.00005, yaw_deg=min(yaw_deg, 0.02))
        t = start

        if self.controller.axis_yaw_straight_final_enabled:
            # v34: strict RC capture -> exact yaw hold -> frozen-axis straight.
            for _ in range(self.controller.final_rc_lock_stable_steps + 4):
                self.call_at(t, aligned)
                t += 0.05
                if self.controller.phase == DockPhase.PRECISION_YAW_ALIGN:
                    break
            self.assertTrue(self.controller._final_rc_locked)
            self.assertEqual(self.controller.phase, DockPhase.PRECISION_YAW_ALIGN)

            self.call_at(t, aligned)
            self.assertEqual(self.controller.phase, DockPhase.PRECISION_YAW_HOLD)
            hold_started = t
            for offset in (0.1, 0.2, self.controller.precision_yaw_hold_s + 0.05):
                self.call_at(hold_started + offset, aligned)
            t = hold_started + self.controller.precision_yaw_hold_s + 0.10
            self.assertEqual(self.controller.phase, DockPhase.FINAL_STRAIGHT_APPROACH)
            self.assertTrue(self.controller.yaw_verified)
            self.assertTrue(self.controller.final_yaw_zero_locked)
            self.assertTrue(self.controller.straight_axis_latched)
            return t

        if self.controller.forward_coupled_alignment_enabled:
            # v33: no mandatory in-place precision-yaw or stationary near-axis
            # phase.  RC/yaw/camera converge in one moving servo and latch the
            # final straight leg as soon as strict geometry is simultaneously good.
            for _ in range(self.controller.final_rc_lock_stable_steps + 8):
                cmd = self.call_at(t, aligned)
                t += 0.05
                if self.controller.phase == DockPhase.FINAL_STRAIGHT_APPROACH:
                    break
                self.assertGreaterEqual(cmd.v, 0.0)
            self.assertEqual(self.controller.phase, DockPhase.FINAL_STRAIGHT_APPROACH)
            self.assertTrue(self.controller.yaw_verified)
            self.assertTrue(self.controller.final_yaw_zero_locked)
            self.assertTrue(self.controller.straight_axis_latched)
            return t

        def acquire_rc_and_yaw(t0: float) -> float:
            t1 = t0
            for _ in range(self.controller.final_rc_lock_stable_steps + 2):
                self.call_at(t1, aligned)
                t1 += 0.05
                if self.controller.phase == DockPhase.PRECISION_YAW_ALIGN:
                    break
            self.assertTrue(self.controller._final_rc_locked)
            self.assertEqual(self.controller.phase, DockPhase.PRECISION_YAW_ALIGN)

            self.call_at(t1, aligned)
            self.assertEqual(self.controller.phase, DockPhase.PRECISION_YAW_HOLD)
            hold_started = t1
            for offset in (0.1, 0.2):
                self.call_at(hold_started + offset, aligned)
            t1 = hold_started + self.controller.precision_yaw_hold_s + 0.05
            self.call_at(t1, aligned)
            return t1

        # First precision yaw occurs before camera steering.
        t = acquire_rc_and_yaw(t)
        self.assertTrue(self.controller.final_yaw_zero_locked)
        self.assertEqual(self.controller.phase, DockPhase.STRAIGHT_APPROACH)
        self.assertFalse(self.controller.straight_axis_latched)

        # Emulate the live layer's mandatory fresh near-field LiDAR+RGB sync.
        self.controller.notify_near_axis_refresh_for_straight()
        self.assertTrue(self.controller._near_axis_refreshed)
        self.assertFalse(self.controller._final_rc_locked)
        self.assertFalse(self.controller.final_yaw_zero_locked)

        # The refreshed axis invalidates old locks, so recapture/re-square once.
        t = acquire_rc_and_yaw(t + 0.1)
        self.assertEqual(self.controller.phase, DockPhase.FINAL_STRAIGHT_APPROACH)
        self.assertTrue(self.controller.yaw_verified)
        self.assertTrue(self.controller.final_yaw_zero_locked)
        self.assertTrue(self.controller.straight_axis_latched)
        return t

    def test_live_config_uses_post_yaw_refresh_three_mm_gate_and_sixty_second_initial_tuning(self):
        self.assertAlmostEqual(self.cfg["visual_servo"]["final_tag_depth_m"], 0.50, places=9)
        self.assertAlmostEqual(self.cfg["visual_servo"]["final_success_hold_s"], 1.5, places=9)
        self.assertAlmostEqual(self.cfg["visual_servo"]["centerline_hold_s"], 0.25, places=9)
        self.assertAlmostEqual(self.cfg["visual_servo"]["centerline_lock_target_m"], 0.001, places=9)
        self.assertAlmostEqual(self.controller.centerline_lock_tolerance_m, 0.001, places=9)
        self.assertEqual(self.cfg["visual_servo"]["centerline_lock_stable_steps"], 5)
        self.assertAlmostEqual(self.cfg["visual_servo"]["yaw_centerline_guard_m"], 0.012, places=9)
        self.assertEqual(self.cfg["visual_servo"]["yaw_centerline_guard_steps"], 4)
        self.assertFalse(self.cfg["visual_servo"]["autonomous_reverse_recovery_enabled"])
        self.assertAlmostEqual(self.cfg["visual_servo"]["yaw_hold_s"], 1.5, places=9)
        self.assertAlmostEqual(self.cfg["visual_servo"]["yaw_align_speed_deg_s"], 2.0, places=9)
        self.assertAlmostEqual(self.cfg["visual_servo"]["coarse_yaw_tolerance_deg"], 4.0, places=9)
        self.assertAlmostEqual(self.cfg["visual_servo"]["coarse_yaw_hold_s"], 0.3, places=9)
        self.assertAlmostEqual(self.cfg["visual_servo"]["precision_yaw_speed_deg_s"], 0.35, places=9)
        self.assertAlmostEqual(self.cfg["visual_servo"]["precision_yaw_tolerance_deg"], 0.05, places=9)
        self.assertAlmostEqual(self.cfg["visual_servo"]["final_latched_lateral_tolerance_m"], 0.0001, places=9)
        self.assertAlmostEqual(self.cfg["visual_servo"]["final_camera_x_tolerance_m"], 0.0001, places=9)
        self.assertAlmostEqual(self.cfg["visual_servo"]["final_straight_realign_error_m"], 0.0003, places=9)
        world = self.cfg["pose_fusion"]["seer_localization"]["world_axis_lock"]
        self.assertTrue(world["post_yaw_refresh_enabled"])
        self.assertEqual(world["post_yaw_refresh_samples"], world["samples"])
        self.assertAlmostEqual(world["post_yaw_refresh_timeout_s"], 2.5, places=9)
        self.assertFalse(world["near_axis_refresh_required"])
        self.assertAlmostEqual(world["near_axis_refresh_depth_m"], 1.10, places=9)
        self.assertAlmostEqual(world["near_axis_settle_timeout_s"], 8.0, places=9)
        self.assertAlmostEqual(world["near_axis_sync_yaw_gate_deg"], 0.30, places=9)
        self.assertAlmostEqual(self.cfg["visual_servo"]["final_rc_capture_lookahead_m"], 0.04, places=9)
        self.assertFalse(self.cfg["visual_servo"]["final_axis_sync_after_yaw_enabled"])
        self.assertFalse(self.cfg["visual_servo"]["forward_coupled_alignment_enabled"])
        self.assertTrue(self.cfg["visual_servo"]["axis_yaw_straight_final_enabled"])
        self.assertAlmostEqual(self.cfg["visual_servo"]["final_straight_heading_deadband_deg"], 0.18, places=9)
        self.assertAlmostEqual(self.cfg["visual_servo"]["final_straight_heading_release_deg"], 0.50, places=9)
        self.assertAlmostEqual(self.cfg["live_max_runtime_s"], 300.0, places=9)
        self.assertAlmostEqual(self.cfg["dock_params"]["max_linear_mps"], 0.10, places=9)
        self.assertAlmostEqual(self.cfg["dock_params"]["max_final_linear_mps"], 0.075, places=9)
        self.assertAlmostEqual(self.cfg["visual_servo"]["final_straight_max_linear_mps"], 0.07, places=9)
        self.assertAlmostEqual(self.cfg["visual_servo"]["final_straight_range_speed_gain"], 0.75, places=9)
        self.assertAlmostEqual(self.cfg["visual_servo"]["final_straight_heading_hold_limit_rps"], 0.0009, places=9)
        self.assertAlmostEqual(self.cfg["visual_servo"]["centerline_realign_heading_deg"], 15.0, places=9)
        self.assertEqual(self.cfg["visual_servo"]["straight_heading_hold_gain"], 0.0)
        self.assertEqual(self.cfg["visual_servo"]["straight_heading_limit_rps"], 0.0)
        self.assertEqual(self.cfg["visual_servo"]["straight_du_hold_gain"], 0.0)
        self.assertEqual(self.cfg["visual_servo"]["straight_du_hold_limit_rps"], 0.0)
        self.assertEqual(self.cfg["visual_servo"]["centerline_heading_gain"], 0.0)
        self.assertEqual(self.cfg["visual_servo"]["centerline_heading_limit_rps"], 0.0)
        self.assertAlmostEqual(self.cfg["visual_servo"]["centerline_fov_drive_nudge_limit_rps"], 0.026, places=9)
        self.assertTrue(self.cfg["visual_servo"]["straight_recenter_enabled"])
        self.assertGreater(self.cfg["visual_servo"]["straight_recenter_omega_limit_rps"], 0.0)
        self.assertTrue(self.cfg["visual_servo"]["require_post_yaw_axis_refresh"])
        self.assertTrue(self.cfg["visual_servo"]["final_rc_first_enabled"])
        self.assertGreater(
            self.cfg["visual_servo"]["straight_axis_trim_gain"],
            self.cfg["visual_servo"]["straight_camera_x_trim_gain"],
        )
        self.assertAlmostEqual(self.cfg["visual_servo"]["final_rc_lock_release_m"], 0.00035, places=9)
        self.assertAlmostEqual(self.cfg["visual_servo"]["pre_near_sync_rc_tolerance_m"], 0.002, places=9)
        self.assertAlmostEqual(self.cfg["visual_servo"]["pre_near_sync_rc_release_m"], 0.003, places=9)
        self.assertEqual(self.cfg["visual_servo"]["pre_near_sync_rc_lock_stable_steps"], 4)
        self.assertTrue(self.cfg["visual_servo"]["final_rc_recovery_enabled"])
        # Automatic motion is refreshed at the Adapter's 10 Hz transport limit;
        # short visual jitter is bridged without turning a stale pose into a long
        # open-loop command.
        self.assertAlmostEqual(self.cfg["camera"]["control_visual_grace_s"], 0.30, places=9)
        self.assertEqual(self.cfg["seer"]["duration_ms"], 1200)
        self.assertAlmostEqual(self.cfg["seer"]["motion_command_hz"], 6.0, places=9)
        self.assertEqual(self.cfg["seer"]["max_consecutive_motion_ack_timeouts"], 4)



    def test_near_axis_sync_hold_blocks_yaw_reentry_until_refresh_finishes(self):
        """A latched near-axis window must be immune to verification-yaw jitter."""
        self.controller._coarse_yaw_verified = True
        self.controller._precision_axis_refreshed = True
        self.controller._centerline_verified = True
        self.controller._final_rc_locked = True
        self.controller._final_yaw_zero_locked = True
        self.controller.phase = DockPhase.STRAIGHT_APPROACH

        self.controller.begin_near_axis_sync_hold()
        self.assertTrue(self.controller.near_axis_sync_hold_active)

        # This would normally exceed the strict 0.08-degree release threshold
        # and re-enter PRECISION_YAW_ALIGN.  During the transactional sync hold
        # the controller must stay stopped instead.
        jittered = obs(
            depth=0.95, distance=1.30, wall_distance=1.30,
            lateral=0.0007, yaw_deg=1.10, du_px=-12.0,
        )
        cmd = self.call_at(20.0, jittered)
        self.assertEqual((cmd.v, cmd.omega), (0.0, 0.0))
        self.assertEqual(self.controller.phase, DockPhase.STRAIGHT_APPROACH)
        self.assertTrue(self.controller.near_axis_sync_hold_active)

        self.controller.notify_near_axis_refresh_for_straight()
        self.assertFalse(self.controller.near_axis_sync_hold_active)
        self.assertTrue(self.controller._near_axis_refreshed)

    def test_v31_recorded_yaw_jitter_replay_stays_in_near_sync_then_can_finish(self):
        """Legacy sync latch stays fail-safe; v34 then uses RC->yaw->straight."""
        self.controller._coarse_yaw_verified = True
        self.controller._precision_axis_refreshed = True
        self.controller._centerline_verified = True
        self.controller.phase = DockPhase.STRAIGHT_APPROACH
        self.controller.begin_near_axis_sync_hold()

        replay_yaw_deg = (-0.0397, -0.1470, -0.0853, 0.0054, 0.5888, 0.5836, -0.42, 0.31)
        t = 40.0
        for yaw_deg in replay_yaw_deg:
            cmd = self.call_at(t, obs(depth=0.95, distance=1.31, wall_distance=1.31,
                                      lateral=0.00074, yaw_deg=yaw_deg, du_px=-4.0))
            self.assertEqual((cmd.v, cmd.omega), (0.0, 0.0))
            self.assertEqual(self.controller.phase, DockPhase.STRAIGHT_APPROACH)
            t += 0.1

        self.controller.notify_near_axis_refresh_for_straight()
        self.assertFalse(self.controller.near_axis_sync_hold_active)
        # v34 does not require this legacy sync in production, but if it is
        # invoked the controller must still recapture RC and yaw before straight.
        t = self.verify_precision_yaw(t + 0.1, yaw_deg=0.02)
        self.assertEqual(self.controller.phase, DockPhase.FINAL_STRAIGHT_APPROACH)

    def test_centerline_turn_stops_at_fov_boundary_then_drives_straight_on_converging_intercept(self):
        # Positive lateral produces a positive geometric turn.  Positive DU means
        # that same yaw would push the already-right-side tag farther outward.
        edge = obs(
            depth=0.95,
            distance=1.25,
            lateral=0.08,
            yaw_deg=0.0,
            du_px=180.0,
            fov_margin_normalized=-0.95,
        )
        self.controller.phase = DockPhase.CENTERLINE_TURN
        cmd = self.call_at(0.0, edge)
        self.assertGreater(cmd.v, 0.0)
        self.assertLess(cmd.omega, 0.0)
        self.assertLessEqual(abs(cmd.omega), 0.026 + 1e-12)
        self.assertEqual(self.controller.phase, DockPhase.CENTERLINE_DRIVE)

        # On the next tick the current diagonal heading already reduces the
        # centreline error.  Near the FOV edge the robot keeps translating on
        # that intercept while adding only a small inward visibility yaw.
        converging_edge = obs(
            depth=0.95,
            distance=1.25,
            lateral=0.08,
            yaw_deg=20.0,
            du_px=180.0,
            fov_margin_normalized=-0.95,
        )
        cmd = self.call_at(0.1, converging_edge)
        self.assertEqual(self.controller.phase, DockPhase.CENTERLINE_DRIVE)
        self.assertGreater(cmd.v, 0.0)
        self.assertLess(cmd.omega, 0.0)
        self.assertLessEqual(abs(cmd.omega), 0.026 + 1e-12)

    def test_stopped_run_geometry_is_forward_converging_at_fov_edge(self):
        # 2026-09-04 stopped run just before ABORTED: lateral ~= -178 mm and
        # yaw ~= -26.8 deg.  A straight forward step must reduce |lateral|.
        edge = obs(
            depth=1.18,
            distance=1.778,
            lateral=-0.178,
            yaw_deg=-26.8,
            du_px=-504.0,
            fov_margin_normalized=-0.90,
        )
        self.assertTrue(self.controller.centerline_forward_converges(edge))
        self.controller.phase = DockPhase.CENTERLINE_DRIVE
        self.controller._centerline_target_m = 1.38
        cmd = self.call_at(0.0, edge)
        self.assertGreater(cmd.v, 0.0)
        self.assertGreater(cmd.omega, 0.0)
        self.assertLessEqual(abs(cmd.omega), 0.026 + 1e-12)

    def test_20260907_eight_mm_residual_still_has_forward_zero_crossing(self):
        # FIX6 used a fixed 5 cm look-ahead.  At 8.08 mm lateral and -20.61 deg
        # yaw that look-ahead passes *through* zero and incorrectly says the
        # heading diverges, which triggered FOV reverse recovery.  The exact
        # zero crossing is only ~23 mm ahead and must remain a forward command.
        o = obs(
            depth=0.797,
            distance=1.18,
            lateral=-0.008082,
            yaw_deg=-20.6138,
            du_px=-430.0,
            fov_margin_normalized=-0.8,
        )
        self.controller.phase = DockPhase.CENTERLINE_DRIVE
        self.controller._centerline_target_m = 1.05
        self.assertTrue(self.controller.centerline_forward_converges(o))
        cmd = self.controller.request_visibility_recovery(o)
        self.assertEqual(self.controller.phase, DockPhase.CENTERLINE_DRIVE)
        self.assertGreater(cmd.v, 0.0)
        self.assertGreater(cmd.omega, 0.0)
        self.assertLessEqual(abs(cmd.omega), 0.026 + 1e-12)
        self.assertGreaterEqual(cmd.v, 0.0)

    def test_fov_limiter_never_reverses_requested_centerline_turn(self):
        edge = obs(
            depth=0.95, distance=1.25, lateral=0.08, yaw_deg=0.0,
            du_px=180.0, fov_margin_normalized=-0.82,
        )
        raw = 0.06
        limited, active = self.controller._limit_turn_to_keep_tag_visible(edge, raw)
        self.assertTrue(active)
        self.assertGreaterEqual(limited, 0.0)
        self.assertLess(limited, raw)

    def test_centerline_requires_fresh_stationary_verify_before_yaw_alignment(self):
        self.verify_centerline()

    def test_yaw_alignment_command_is_exactly_two_degrees_per_second(self):
        self.verify_centerline(yaw_deg=5.0)
        for i in range(self.controller.verification_window):
            cmd = self.call_at(0.1 + i * 0.1, obs(depth=0.78, distance=1.18, lateral=0.001, yaw_deg=5.0))
        self.assertEqual(self.controller.phase, DockPhase.YAW_ALIGN)
        self.assertAlmostEqual(abs(cmd.omega), math.radians(2.0), places=10)
        self.assertLess(cmd.omega, 0.0)

    def test_lagging_sub_mm_median_cannot_hide_current_3p4mm_axis_error(self):
        # Reproduce the 2026-09-07 failure mode: old verification median was
        # about 0.987 mm while the current fresh fused value was about 3.4 mm.
        old_good = obs(depth=0.78, distance=1.18, lateral=0.000987, yaw_deg=5.0)
        current_bad = obs(depth=0.78, distance=1.18, lateral=0.0034, yaw_deg=5.0)
        self.controller.phase = DockPhase.CENTERLINE_DRIVE
        self.controller._centerline_target_m = 1.10
        for i in range(self.controller.verification_window):
            self.call_at(i * 0.05, old_good)
        cmd = self.call_at(1.0, current_bad)
        self.assertNotEqual(self.controller.phase, DockPhase.YAW_ALIGN)
        self.assertFalse(self.controller.centerline_verified)
        self.assertGreaterEqual(cmd.v, 0.0)

    def test_centerline_verify_rejects_settled_error_outside_one_mm(self):
        good = obs(depth=0.78, distance=1.18, lateral=0.0008, yaw_deg=5.0)
        settled_bad = obs(depth=0.78, distance=1.18, lateral=0.0034, yaw_deg=5.0)
        self.controller.phase = DockPhase.CENTERLINE_DRIVE
        self.controller._centerline_target_m = 1.10
        self.call_at(0.0, good)
        self.assertEqual(self.controller.phase, DockPhase.CENTERLINE_HOLD)
        self.call_at(0.1, settled_bad)
        self.assertNotEqual(self.controller.phase, DockPhase.YAW_ALIGN)
        self.assertFalse(self.controller.centerline_verified)

    def test_yaw_stops_and_recenters_after_two_current_axis_samples_over_three_mm(self):
        t = self.verify_centerline(yaw_deg=5.0)
        bad = obs(depth=0.78, distance=1.18, lateral=0.020, yaw_deg=5.0)
        cmd = None
        for i in range(self.controller.yaw_centerline_guard_steps):
            cmd = self.call_at(t + 0.1 * (i + 1), bad)
        self.assertEqual(self.controller.phase, DockPhase.CENTERLINE_TURN)
        assert cmd is not None
        self.assertEqual((cmd.v, cmd.omega), (0.0, 0.0))
        self.assertFalse(self.controller.centerline_verified)

    def test_single_camera_axis_spike_does_not_knock_yaw_alignment_off_axis(self):
        stable = obs(depth=0.78, distance=1.18, lateral=0.001, yaw_deg=8.0)
        spike = obs(depth=0.78, distance=1.18, lateral=0.020, yaw_deg=8.0)
        self.verify_centerline(yaw_deg=8.0)
        # Build a robust history while coarse yaw alignment is proceeding.
        for i in range(self.controller.verification_window):
            self.call_at(0.1 + i * 0.1, stable)
        self.assertEqual(self.controller.phase, DockPhase.YAW_ALIGN)
        self.call_at(1.0, spike)
        self.assertEqual(self.controller.phase, DockPhase.YAW_ALIGN)
        self.assertLess(abs(self.controller.verification_lateral_m or 0.0), self.controller.centerline_recenter_tolerance_m)

    def test_sustained_axis_error_during_yaw_returns_to_centerline_alignment(self):
        stable = obs(depth=0.78, distance=1.18, lateral=0.001, yaw_deg=8.0)
        bad = obs(depth=0.78, distance=1.18, lateral=0.025, yaw_deg=8.0)
        self.verify_centerline(yaw_deg=8.0)
        for i in range(self.controller.verification_window):
            self.call_at(0.1 + i * 0.1, stable)
        for i in range(self.controller.verification_window + 2):
            self.call_at(1.0 + i * 0.1, bad)
        self.assertIn(self.controller.phase, (DockPhase.CENTERLINE_TURN, DockPhase.CENTERLINE_DRIVE))
        self.assertFalse(self.controller.centerline_verified)
        self.assertFalse(self.controller._coarse_yaw_verified)

    def test_yaw_still_holds_for_configured_time_after_immediate_centerline_lock(self):
        t = self.verify_centerline(yaw_deg=2.0)
        self.verify_yaw(t + 0.2, yaw_deg=0.1)

    def test_yaw_hold_completion_waits_for_fresh_axis_then_releases_forward(self):
        self.verify_centerline(yaw_deg=2.0)
        aligned = obs(depth=0.78, distance=1.18, lateral=0.001, yaw_deg=0.1)
        self.controller.phase = DockPhase.YAW_ALIGN
        t = 1.0
        while self.controller.phase != DockPhase.YAW_HOLD:
            self.call_at(t, aligned)
            t += 0.1
        hold_start = t - 0.1
        for offset in (0.1, 0.2, 0.3):
            self.call_at(hold_start + offset, aligned)
        cmd = self.call_at(hold_start + self.controller.coarse_yaw_hold_s + 0.05, aligned)
        self.assertEqual(self.controller.phase, DockPhase.POST_YAW_AXIS_REFRESH)
        self.assertEqual((cmd.v, cmd.omega), (0.0, 0.0))

        self.controller.notify_world_axis_refresh_for_straight()
        cmd = self.call_at(hold_start + self.controller.coarse_yaw_hold_s + 0.10, aligned)
        self.assertEqual(self.controller.phase, DockPhase.STRAIGHT_APPROACH)
        self.assertGreater(cmd.v, 0.0)
        self.assertLessEqual(abs(cmd.omega), self.controller.straight_recenter_omega_limit_rps)

    def test_yaw_hold_timer_starts_immediately_and_ignores_short_state_flicker(self):
        self.verify_centerline(yaw_deg=2.0)
        aligned = obs(depth=0.78, distance=1.18, lateral=0.001, yaw_deg=0.1)
        self.controller.phase = DockPhase.YAW_ALIGN
        t = 1.0
        hold_started = None
        for _ in range(self.controller.verification_window + 3):
            self.call_at(t, aligned)
            if self.controller.phase == DockPhase.YAW_HOLD:
                hold_started = t
                break
            t += 0.1
        self.assertIsNotNone(hold_started)
        assert hold_started is not None
        with patch("seer_docking.visual_servo.time.monotonic", return_value=hold_started + 0.20):
            self.assertAlmostEqual(self.controller.yaw_hold_elapsed_s, 0.20, places=6)

        # Old code reset the hold immediately because 0.015 rad/s > 0.01.
        mild_odom_flicker = obs(
            depth=0.78, distance=1.18, lateral=0.001, yaw_deg=0.1, omega=0.015
        )
        self.call_at(hold_started + 0.25, mild_odom_flicker)
        self.assertEqual(self.controller.phase, DockPhase.YAW_HOLD)
        with patch("seer_docking.visual_servo.time.monotonic", return_value=hold_started + 0.30):
            self.assertGreater(self.controller.yaw_hold_elapsed_s, 0.25)

        # Even a slightly larger one-frame spike is tolerated inside the grace window.
        spike = obs(depth=0.78, distance=1.18, lateral=0.001, yaw_deg=0.1, omega=0.03)
        self.call_at(hold_started + 0.35, spike)
        self.call_at(hold_started + 0.45, aligned)
        with patch("seer_docking.visual_servo.time.monotonic", return_value=hold_started + 0.50):
            self.assertGreater(self.controller.yaw_hold_elapsed_s, 0.45)

    def test_final_forward_leg_recenters_to_refreshed_axis_without_stopping(self):
        t = self.verify_centerline(yaw_deg=2.0)
        t = self.verify_yaw(t + 0.2, yaw_deg=0.1)
        # Simulate the one-shot post-yaw world-axis refresh.  The controller must
        # keep STRAIGHT_APPROACH latched, clear stale verification samples, and
        # correct the new lateral error while v stays positive.
        self.controller.notify_world_axis_refresh_for_straight()
        shifted = obs(depth=0.60, distance=1.02, lateral=0.012, yaw_deg=0.0)
        cmd = self.call_at(t + 0.2, shifted)
        self.assertEqual(self.controller.phase, DockPhase.STRAIGHT_APPROACH)
        self.assertFalse(self.controller.straight_axis_latched)
        self.assertGreater(cmd.v, 0.0)
        self.assertGreater(cmd.omega, 0.0)
        self.assertLessEqual(abs(cmd.omega), self.controller.straight_recenter_omega_limit_rps)

    def test_large_straight_drift_is_handled_by_rc_first_before_exact_yaw(self):
        t = self.verify_centerline(yaw_deg=2.0)
        t = self.verify_yaw(t + 0.2, yaw_deg=0.1)
        bad = obs(depth=0.60, distance=1.02, lateral=0.050, yaw_deg=9.0)
        cmd = self.call_at(t + 0.2, bad)
        # v34 follows the requested physical order: lateral RC capture first.
        self.assertEqual(self.controller.phase, DockPhase.STRAIGHT_APPROACH)
        self.assertGreater(cmd.v, 0.0)
        self.assertLessEqual(abs(cmd.omega), self.controller.final_rc_capture_omega_limit_rps + 1e-9)
        self.assertFalse(self.controller._final_rc_locked)

    def test_post_yaw_three_mm_rc_error_is_corrected_before_camera(self):
        t = self.verify_centerline(yaw_deg=2.0)
        t = self.verify_yaw(t + 0.2, yaw_deg=0.1)
        # Camera wants positive yaw, but RC is 3 mm left of the physical axis.
        # RC-first mode must command negative yaw until RC returns inside 2 mm.
        shifted = obs(depth=0.70, distance=1.10, wall_distance=1.10, lateral=-0.003, yaw_deg=0.0, du_px=-19.7)
        cmd = self.call_at(t + 0.2, shifted)
        self.assertEqual(self.controller.phase, DockPhase.STRAIGHT_APPROACH)
        self.assertGreater(cmd.v, 0.0)
        self.assertLess(cmd.omega, 0.0)
        self.assertFalse(self.controller._final_rc_locked)


    def test_centerline_drive_does_not_camera_center_when_fov_is_safe(self):
        # Even with a large image offset, no DU-based correction is allowed while
        # there is sufficient FOV margin.  Marker-axis geometry remains in charge.
        o = obs(
            depth=0.85,
            distance=1.25,
            lateral=0.04,
            yaw_deg=0.0,
            du_px=250.0,
            fov_margin_normalized=-0.30,
        )
        cmd = self.controller._curve_with_fov_priority(o, 0.08, 0.0)
        self.assertGreater(cmd.v, 0.0)
        self.assertAlmostEqual(cmd.omega, 0.0, places=9)

    def test_camera_marker_x_metric_is_in_metres(self):
        o = obs(depth=0.50, du_px=3.6)  # fx=600 -> 0.50 * 3.6 / 600 = 0.003 m
        self.assertAlmostEqual(o.camera_marker_x_m, 0.003, places=9)

    def test_final_straight_does_not_steer_from_camera_error_between_two_and_three_mm(self):
        t = self.verify_centerline(yaw_deg=2.0)
        t = self.verify_yaw(t + 0.2, yaw_deg=0.1)
        t = self.verify_precision_yaw(t + 0.2, yaw_deg=0.02)
        o = obs(depth=0.40, distance=0.74, wall_distance=0.74, lateral=0.00005, yaw_deg=0.0, du_px=-4.14)
        self.assertGreater(abs(o.camera_marker_x_m), 0.002)
        self.assertLess(abs(o.camera_marker_x_m), 0.003)
        cmd = self.call_at(t + 0.20, o)
        self.assertEqual(self.controller.phase, DockPhase.FINAL_STRAIGHT_APPROACH)
        self.assertGreater(cmd.v, 0.0)
        self.assertAlmostEqual(cmd.omega, 0.0, places=12)

    def test_final_hold_rejects_camera_x_error_over_point_one_mm(self):
        t = self.verify_centerline(yaw_deg=2.0)
        t = self.verify_yaw(t + 0.2, yaw_deg=0.1)
        t = self.verify_precision_yaw(t + 0.2, yaw_deg=0.1)
        # 0.24 px at 0.50 m and fx=600 is 0.20 mm, so the strict 0.1 mm
        # robust camera-X gate must keep precision approach active.
        bad_camera_x = obs(depth=0.50, distance=0.94, wall_distance=0.72, lateral=0.00005, yaw_deg=0.02, du_px=0.24)
        cmd = self.call_at(t + 0.2, bad_camera_x)
        self.assertEqual(self.controller.phase, DockPhase.STRAIGHT_APPROACH)
        self.assertGreaterEqual(cmd.v, 0.0)

        # 0.06 px at 0.50 m is 0.05 mm and is inside the requested 0.1 mm gate.
        good_camera_x = obs(depth=0.50, distance=0.94, wall_distance=0.72, lateral=0.00005, yaw_deg=0.02, du_px=0.06)
        cmd = None
        tt = t + 0.3
        # The terminal gate intentionally uses the robust median+EMA residual;
        # several good frames are required to flush a prior 0.20 mm sample.
        for _ in range(self.controller.straight_camera_x_filter_window + 4):
            cmd = self.call_at(tt, good_camera_x)
            tt += 0.05
            if self.controller.phase == DockPhase.FINAL_HOLD:
                break
        self.assertEqual(self.controller.phase, DockPhase.FINAL_HOLD)
        self.assertEqual((cmd.v, cmd.omega), (0.0, 0.0))

    def test_final_forward_range_uses_rotation_center_wall_target_not_half_meter_camera_depth(self):
        self.controller._coarse_yaw_verified = True
        self.controller._precision_axis_refreshed = True
        self.controller._centerline_verified = True
        self.controller._yaw_verified = True
        self.controller._straight_axis_latched = True
        self.controller.phase = DockPhase.FINAL_STRAIGHT_APPROACH
        # Camera depth can already be around the old 0.50 m target while the
        # rotation centre is still 0.90 m from the wall.  Keep advancing.
        far = obs(depth=0.50, distance=0.90, wall_distance=0.90, lateral=0.00005, yaw_deg=0.02, du_px=0.06)
        cmd = self.call_at(10.0, far)
        self.assertGreater(cmd.v, 0.0)
        self.assertNotEqual(self.controller.phase, DockPhase.FINAL_HOLD)

        # At the configured 0.72 m RC-to-wall target, stop for final hold.
        at_target = obs(depth=0.35, distance=0.72, wall_distance=0.72, lateral=0.00005, yaw_deg=0.02, du_px=0.06)
        cmd = self.call_at(10.1, at_target)
        self.assertEqual(self.controller.phase, DockPhase.FINAL_HOLD)
        self.assertEqual((cmd.v, cmd.omega), (0.0, 0.0))

    def test_v30_recorded_failure_shape_now_uses_serial_rc_yaw_straight_without_reverse(self):
        self.controller._coarse_yaw_verified = True
        self.controller._precision_axis_refreshed = True
        self.controller._centerline_verified = True
        self.controller.phase = DockPhase.STRAIGHT_APPROACH
        t = 30.0
        commands = []

        # RC is not yet at the 0.1 mm terminal band, so forward RC capture is
        # allowed even while yaw is several degrees off.
        for yaw_deg in (-2.8319, -2.2, -1.4, -0.7):
            cmd = self.call_at(t, obs(depth=0.957, distance=1.316, wall_distance=1.316,
                                      lateral=0.000625, yaw_deg=yaw_deg, du_px=26.8*yaw_deg))
            commands.append(cmd)
            self.assertGreaterEqual(cmd.v, 0.0)
            t += 0.10

        # Once RC is truly on the axis, exact yaw is completed while stopped.
        t = self.verify_precision_yaw(t + 0.1, yaw_deg=0.02)
        self.assertEqual(self.controller.phase, DockPhase.FINAL_STRAIGHT_APPROACH)

        for wall_m in (1.15, 0.95, 0.82, 0.76, 0.74, 0.72):
            cmd = self.call_at(t, obs(depth=max(0.35, wall_m - 0.36), distance=wall_m,
                                      wall_distance=wall_m, lateral=0.00005,
                                      yaw_deg=0.02, du_px=0.05))
            commands.append(cmd)
            t += 0.10
            if self.controller.phase == DockPhase.FINAL_HOLD:
                break
        self.assertEqual(self.controller.phase, DockPhase.FINAL_HOLD)
        self.assertTrue(all(c.v >= -1e-12 for c in commands))

    def test_camera_only_space_recovery_cancels_reverse_after_yaw_zero_resolves_error(self):
        """A moderate yaw/camera residual near the wall is corrected while creeping forward."""
        self.controller._coarse_yaw_verified = True
        self.controller._precision_axis_refreshed = True
        self.controller.phase = DockPhase.STRAIGHT_APPROACH

        yaw_biased = obs(depth=0.40, distance=0.755, wall_distance=0.755,
                         lateral=0.00005, yaw_deg=1.2, du_px=12.0)
        cmd = self.call_at(20.0, yaw_biased)
        self.assertEqual(self.controller.phase, DockPhase.STRAIGHT_APPROACH)
        self.assertGreater(cmd.v, 0.0)
        self.assertNotEqual(cmd.omega, 0.0)
        self.assertFalse(self.controller._final_rc_recovery_active)

        squared_and_centered = obs(depth=0.40, distance=0.755, wall_distance=0.755,
                                   lateral=0.00005, yaw_deg=0.02, du_px=0.06)
        for i in range(8):
            cmd = self.call_at(20.1 + i * 0.05, squared_and_centered)
            if self.controller.phase == DockPhase.FINAL_STRAIGHT_APPROACH:
                break
        self.assertFalse(self.controller._final_rc_recovery_active)
        self.assertNotEqual(self.controller.phase, DockPhase.RECOVERY_REVERSE)

    def test_insufficient_final_room_squares_yaw_then_reverses_and_recaptures_rc(self):
        t = self.verify_centerline(yaw_deg=2.0)
        t = self.verify_yaw(t + 0.2, yaw_deg=0.1)
        self.controller.phase = DockPhase.STRAIGHT_APPROACH

        cramped = obs(
            depth=0.40,
            distance=0.755,
            wall_distance=0.755,
            lateral=0.020,
            yaw_deg=1.5,
            du_px=-4.0,
        )
        cmd = None
        for i in range(self.controller.final_rc_space_trigger_steps):
            cmd = self.call_at(t + 0.20 + 0.05 * i, cramped)
        self.assertIsNotNone(cmd)
        self.assertEqual(self.controller.phase, DockPhase.RECOVERY_ALIGN)
        self.assertEqual((cmd.v, cmd.omega), (0.0, 0.0))
        self.assertTrue(self.controller._final_rc_recovery_active)

        # Recovery must align yaw close to zero before any negative velocity.
        align = obs(
            depth=0.40,
            distance=0.755,
            wall_distance=0.755,
            lateral=0.020,
            yaw_deg=1.0,
            du_px=-4.0,
        )
        cmd = self.call_at(t + 0.50, align)
        self.assertEqual(cmd.v, 0.0)
        self.assertNotEqual(cmd.omega, 0.0)
        self.assertEqual(self.controller.phase, DockPhase.RECOVERY_ALIGN)

        squared = obs(
            depth=0.40,
            distance=0.755,
            wall_distance=0.755,
            lateral=0.020,
            yaw_deg=0.1,
            du_px=-4.0,
        )
        cmd = None
        tt = t + 0.60
        for _ in range(self.controller.verification_window + 2):
            cmd = self.call_at(tt, squared)
            tt += 0.05
            if self.controller.phase == DockPhase.RECOVERY_REVERSE:
                break
        self.assertEqual(self.controller.phase, DockPhase.RECOVERY_REVERSE)
        self.assertEqual((cmd.v, cmd.omega), (0.0, 0.0))

        # Next frame starts a straight reverse; camera-X has no steering role.
        cmd = self.call_at(tt + 0.05, squared)
        self.assertLess(cmd.v, 0.0)
        self.assertEqual(cmd.omega, 0.0)

        target_wall = self.controller._final_rc_recovery_target_wall_m
        self.assertIsNotNone(target_wall)
        backed = obs(
            depth=0.58,
            distance=float(target_wall),
            wall_distance=float(target_wall),
            lateral=0.010,
            yaw_deg=0.1,
            du_px=-4.0,
        )
        cmd = self.call_at(t + 1.0, backed)
        self.assertEqual((cmd.v, cmd.omega), (0.0, 0.0))
        self.assertEqual(self.controller.phase, DockPhase.STRAIGHT_APPROACH)
        self.assertFalse(self.controller._final_rc_locked)

    def test_near_goal_fov_recovery_never_commands_reverse(self):
        self.controller.phase = DockPhase.CENTERLINE_DRIVE
        o = obs(depth=0.62, distance=1.04, lateral=0.01, yaw_deg=2.0)
        cmd = self.controller.request_visibility_recovery(o)
        self.assertNotIn(self.controller.phase, (DockPhase.RECOVERY_ALIGN, DockPhase.RECOVERY_REVERSE))
        self.assertGreaterEqual(cmd.v, 0.0)

    def test_fov_recovery_with_no_reverse_room_turns_inward_instead_of_aborting(self):
        # Reproduces the 2026-09-04 stopped run: base_distance ~=1.778 m,
        # far-FOV threshold 1.80 m, but reverse target capped at 1.55 m.
        self.assertAlmostEqual(self.controller.recovery_max_standoff_m, 1.55, places=9)
        self.controller.phase = DockPhase.CENTERLINE_DRIVE
        o = obs(
            depth=1.18,
            distance=1.778,
            lateral=-0.18,
            yaw_deg=-26.8,
            du_px=-504.0,
            fov_margin_normalized=-0.9,
        )
        cmd = self.controller.request_visibility_recovery(o)
        self.assertNotEqual(self.controller.phase, DockPhase.ABORTED)
        self.assertGreater(cmd.v, 0.0)
        self.assertGreater(cmd.omega, 0.0)
        self.assertLessEqual(abs(cmd.omega), 0.026 + 1e-12)
        self.assertEqual(self.controller.phase, DockPhase.CENTERLINE_DRIVE)
        self.assertEqual(self.controller._recovery_reason, "fov-forward-centerline-no-reverse")

    def test_fov_attempt_limit_holds_translation_and_does_not_abort(self):
        self.controller.phase = DockPhase.CENTERLINE_DRIVE
        self.controller._recovery_attempts = self.controller.recovery_max_attempts
        o = obs(
            depth=1.0,
            distance=1.30,
            lateral=-0.10,
            yaw_deg=-12.0,
            du_px=-280.0,
            fov_margin_normalized=-0.85,
        )
        cmd = self.controller.request_visibility_recovery(o)
        self.assertNotEqual(self.controller.phase, DockPhase.ABORTED)
        self.assertEqual(cmd.v, 0.0)
        self.assertGreater(cmd.omega, 0.0)
        self.assertEqual(self.controller.phase, DockPhase.CENTERLINE_TURN)
        self.assertEqual(self.controller._recovery_reason, "fov-centerline-replan-no-reverse")


if __name__ == "__main__":
    unittest.main()
