from __future__ import annotations

import json
import math
from pathlib import Path
import unittest

import numpy as np

from seer_docking.fov_guard import FovGuardParams, TagFovGuard
from seer_docking.model import DockParams, VelocityCommand
from seer_docking.controller import DockPhase
from seer_docking.visual_servo import CameraVisualServoController, VisualDockObservation


ROOT = Path(__file__).resolve().parents[1]


def _camera_mount() -> np.ndarray:
    # Camera optical Z is base +X, optical X is base -Y, optical Y is base -Z.
    transform = np.eye(4, dtype=float)
    transform[:3, :3] = np.array(
        [[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]],
        dtype=float,
    )
    return transform


def _marker_pose(x_m: float, z_m: float = 1.35) -> np.ndarray:
    transform = np.eye(4, dtype=float)
    transform[:3, 3] = (float(x_m), 0.0, float(z_m))
    return transform


class CenterlineFovStraightTests(unittest.TestCase):
    def setUp(self) -> None:
        cfg = json.loads((ROOT / "config" / "docking.json").read_text(encoding="utf-8"))
        self.cfg = cfg
        self.guard = TagFovGuard(FovGuardParams(**cfg["camera"]["fov_guard"]))
        self.camera_matrix = np.array(
            [[800.0, 0.0, 640.0], [0.0, 800.0, 360.0], [0.0, 0.0, 1.0]],
            dtype=float,
        )
        self.t_base_camera = _camera_mount()

    def test_soft_band_does_not_park_a_converging_straight_intercept(self) -> None:
        pose = _marker_pose(-0.85)
        generic = self.guard.filter_detection(
            VelocityCommand(0.10, 0.0), pose, 0.06, self.t_base_camera,
            self.camera_matrix, (1280, 720), 0.0, 0.0, 0.10, 0.20, 0.30, 0.50,
        )
        self.assertEqual(generic.command.v, 0.0)
        self.assertEqual(generic.reason, "FOV recovery")

        straight = self.guard.filter_converging_straight_detection(
            VelocityCommand(0.10, 0.0), pose, 0.06, self.t_base_camera,
            self.camera_matrix, (1280, 720), 0.0, 0.0, 0.10, 0.10, 0.30, 0.50,
        )
        self.assertGreater(straight.command.v, 0.0)
        self.assertEqual(straight.command.omega, 0.0)
        self.assertGreaterEqual(straight.predicted_margin_px, self.guard.params.hard_margin_px)
        self.assertEqual(straight.reason, "FOV centerline straight-through")

    def test_predicted_edge_risk_keeps_forward_motion_with_small_inward_yaw(self) -> None:
        # A straight 0.10 m/s command would predict only ~68 px of margin,
        # barely above the 64 px hard boundary.  The centreline guard should
        # keep moving forward but mix in only enough inward yaw to restore the
        # configured reserve instead of parking the AMR.
        pose = _marker_pose(-0.90)
        result = self.guard.filter_converging_straight_detection(
            VelocityCommand(0.10, 0.018), pose, 0.06, self.t_base_camera,
            self.camera_matrix, (1280, 720), 0.0, 0.0, 0.10, 0.10, 0.30, 0.50,
        )
        self.assertGreater(result.command.v, 0.0)
        self.assertGreater(result.command.omega, 0.0)
        self.assertLessEqual(result.command.omega, 0.018 + 1e-12)
        reserve = self.guard.params.hard_margin_px + 0.12 * (
            self.guard.params.soft_margin_px - self.guard.params.hard_margin_px
        )
        self.assertGreaterEqual(result.predicted_margin_px, reserve)
        self.assertEqual(result.reason, "FOV centerline inward-nudge")

    def test_hard_margin_still_stops_forward_motion(self) -> None:
        pose = _marker_pose(-0.95)
        straight = self.guard.filter_converging_straight_detection(
            VelocityCommand(0.10, 0.0), pose, 0.06, self.t_base_camera,
            self.camera_matrix, (1280, 720), 0.0, 0.0, 0.10, 0.10, 0.30, 0.50,
        )
        self.assertEqual(straight.command.v, 0.0)
        self.assertEqual(straight.command.omega, 0.0)
        self.assertEqual(straight.reason, "FOV centerline hard-stop")

    def test_impossible_seer_w_spike_is_clamped_before_fov_prediction(self) -> None:
        # Live telemetry can contain a one-frame SEER w spike that is orders of
        # magnitude above the docking command envelope.  It must not turn a
        # comfortably visible tag into a false predictive FOV emergency.
        pose = _marker_pose(-0.55, z_m=1.10)
        nominal = self.guard.filter_converging_straight_detection(
            VelocityCommand(0.06, 0.012), pose, 0.06, self.t_base_camera,
            self.camera_matrix, (1280, 720), 0.02, 0.10,
            0.10, 0.10, 0.30, 0.50,
        )
        spiked = self.guard.filter_converging_straight_detection(
            VelocityCommand(0.06, 0.012), pose, 0.06, self.t_base_camera,
            self.camera_matrix, (1280, 720), 0.02, 5.70,
            0.10, 0.10, 0.30, 0.50,
        )
        self.assertAlmostEqual(spiked.command.v, nominal.command.v, places=9)
        self.assertAlmostEqual(spiked.command.omega, nominal.command.omega, places=9)
        self.assertAlmostEqual(spiked.predicted_margin_px, nominal.predicted_margin_px, places=6)

    def test_current_heading_can_be_latched_as_straight_axis_intercept(self) -> None:
        controller = CameraVisualServoController(
            DockParams(**self.cfg["dock_params"]),
            **self.cfg["visual_servo"],
            camera_forward_m=0.375,
        )
        observation = VisualDockObservation(
            base_distance_m=1.958,
            goal_distance_m=0.93,
            du_px=-300.0,
            target_du_px=0.0,
            marker_pitch_rad=0.0,
            target_pitch_rad=0.0,
            fx_px=800.0,
            tag_depth_m=1.35,
            visible=True,
            angle_reliable=True,
            fused_lateral_m=-0.227,
            fused_yaw_rad=math.radians(-20.0),
        )
        intercept = controller.centerline_current_heading_intercept(observation)
        self.assertIsNotNone(intercept)
        assert intercept is not None
        forward_m, target_m = intercept
        self.assertGreater(forward_m, 0.5)
        self.assertGreater(target_m, self.cfg["dock_params"]["goal_standoff_m"])
        self.assertTrue(controller.latch_centerline_current_heading(observation))

    def test_short_local_intercept_near_axis_is_not_rejected_as_recovery(self) -> None:
        controller = CameraVisualServoController(
            DockParams(**self.cfg["dock_params"]),
            **self.cfg["visual_servo"],
            camera_forward_m=0.375,
        )
        # Reproduces the end of the 2026-09-07 13:28 run: only ~3.3 mm of
        # lateral error remains and the current ~10 deg heading crosses zero
        # roughly 2 cm ahead, still before the protected final zone.
        observation = VisualDockObservation(
            base_distance_m=1.0699,
            goal_distance_m=0.93,
            du_px=-251.0,
            target_du_px=0.0,
            marker_pitch_rad=0.0,
            target_pitch_rad=0.0,
            fx_px=800.0,
            tag_depth_m=0.632,
            visible=True,
            angle_reliable=True,
            fused_lateral_m=-0.00325,
            fused_yaw_rad=math.radians(-10.0),
        )
        intercept = controller.centerline_current_heading_intercept(observation)
        self.assertIsNotNone(intercept)
        assert intercept is not None
        forward_m, target_m = intercept
        self.assertGreater(forward_m, 0.005)
        self.assertLess(forward_m, 0.04)
        self.assertGreaterEqual(
            target_m,
            self.cfg["dock_params"]["goal_standoff_m"]
            + self.cfg["visual_servo"]["centerline_final_clearance_m"],
        )
        controller._recovery_attempts = controller.recovery_max_attempts
        cmd = controller._begin_recovery(observation, reason="geometry")
        self.assertEqual(controller.phase, DockPhase.CENTERLINE_DRIVE)
        self.assertGreaterEqual(cmd.v, 0.0)
        self.assertNotEqual(controller.phase, DockPhase.ABORTED)

    def test_per_amr_wall_limit_aborts_immediately_even_if_camera_reports_room(self) -> None:
        controller = CameraVisualServoController(
            DockParams(**self.cfg["dock_params"]),
            **self.cfg["visual_servo"],
            camera_forward_m=0.375,
        )
        controller._coarse_yaw_verified = True
        controller._precision_axis_refreshed = True
        controller.phase = DockPhase.STRAIGHT_APPROACH
        observation = VisualDockObservation(
            base_distance_m=0.895,
            goal_distance_m=0.93,
            du_px=0.0,
            target_du_px=0.0,
            marker_pitch_rad=0.0,
            target_pitch_rad=0.0,
            fx_px=800.0,
            tag_depth_m=0.60,
            wall_distance_m=0.695,
            visible=True,
            angle_reliable=True,
            fused_lateral_m=0.0,
            fused_yaw_rad=0.0,
        )
        cmd = controller.command(observation)
        self.assertEqual(cmd, VelocityCommand(0.0, 0.0))
        self.assertEqual(controller.phase, DockPhase.ABORTED)

    def test_too_close_without_camera_room_still_aborts_immediately(self) -> None:
        controller = CameraVisualServoController(
            DockParams(**self.cfg["dock_params"]),
            **self.cfg["visual_servo"],
            camera_forward_m=0.375,
        )
        controller._coarse_yaw_verified = True
        controller._precision_axis_refreshed = True
        controller.phase = DockPhase.STRAIGHT_APPROACH
        observation = VisualDockObservation(
            base_distance_m=0.895,
            goal_distance_m=0.93,
            du_px=0.0,
            target_du_px=0.0,
            marker_pitch_rad=0.0,
            target_pitch_rad=0.0,
            fx_px=800.0,
            tag_depth_m=0.54,
            wall_distance_m=0.695,
            visible=True,
            angle_reliable=True,
            fused_lateral_m=0.0,
            fused_yaw_rad=0.0,
        )
        controller.command(observation)
        self.assertEqual(controller.phase, DockPhase.ABORTED)
        self.assertEqual(controller._too_close_revalidate_count, 0)

    def test_post_yaw_refresh_confirms_large_but_stable_axis_correction(self) -> None:
        lock = self.cfg["pose_fusion"]["seer_localization"]["world_axis_lock"]
        self.assertEqual(lock["post_yaw_refresh_max_position_spread_m"], 0.015)
        self.assertEqual(lock["post_yaw_refresh_max_yaw_spread_deg"], 1.0)
        self.assertEqual(lock["post_yaw_refresh_direct_accept_shift_m"], 0.06)
        self.assertEqual(lock["post_yaw_refresh_direct_accept_yaw_shift_deg"], 2.0)
        self.assertEqual(lock["post_yaw_refresh_max_shift_m"], 0.35)
        self.assertEqual(lock["post_yaw_refresh_max_yaw_shift_deg"], 8.0)
        self.assertEqual(lock["post_yaw_refresh_confirm_position_m"], 0.025)
        self.assertEqual(lock["post_yaw_refresh_confirm_yaw_deg"], 1.0)
        source = (ROOT / "src" / "seer_client" / "docking_action.py").read_text(encoding="utf-8")
        self.assertIn("awaiting second-window confirmation", source)
        self.assertIn("confirmed by second stable window", source)
        self.assertIn("POST-YAW AXIS REFRESH hard reject", source)
        self.assertIn("world_axis_refresh_max_shift_m", source)

    def test_turn_exit_reserves_fov_for_the_whole_following_straight(self) -> None:
        fov = self.cfg["camera"]["fov_guard"]
        self.assertEqual(fov["soft_margin_px"], 120.0)
        self.assertEqual(fov["hard_margin_px"], 64.0)
        self.assertEqual(fov["centerline_axis_reserve_extra_px"], 40.0)
        source = (ROOT / "src" / "seer_client" / "docking_action.py").read_text(encoding="utf-8")
        self.assertIn("margin_after_straight_distance_detection", source)
        self.assertIn("FOV-reserved turn exit -> straight", source)
        self.assertIn("filter_converging_straight_detection", source)

    def test_stale_yaw_lock_is_dropped_before_camera_trim_even_when_camera_is_bad(self) -> None:
        controller = CameraVisualServoController(
            DockParams(**self.cfg["dock_params"]),
            **self.cfg["visual_servo"],
            camera_forward_m=0.375,
        )
        controller._coarse_yaw_verified = True
        controller._precision_axis_refreshed = True
        controller._near_axis_refreshed = True
        controller._final_rc_locked = True
        controller._final_rc_lock_count = controller.final_rc_lock_stable_steps
        controller._final_yaw_zero_locked = True
        controller.phase = DockPhase.STRAIGHT_APPROACH
        observation = VisualDockObservation(
            base_distance_m=0.95,
            goal_distance_m=0.93,
            du_px=16.0,
            target_du_px=0.0,
            marker_pitch_rad=0.0,
            target_pitch_rad=0.0,
            fx_px=800.0,
            tag_depth_m=0.50,
            wall_distance_m=0.82,
            v=0.0,
            omega=0.0,
            visible=True,
            angle_reliable=True,
            fused_lateral_m=0.00005,
            fused_yaw_rad=math.radians(0.30),
        )
        cmd = controller.command(observation)
        # v34 drops the stale exact-yaw latch and stops for the explicit
        # yaw-zero phase. Camera error is diagnostic only and cannot steer.
        self.assertEqual(controller.phase, DockPhase.PRECISION_YAW_ALIGN)
        self.assertEqual((cmd.v, cmd.omega), (0.0, 0.0))
        self.assertFalse(controller.final_yaw_zero_locked)

    def test_terminal_gate_uses_robust_camera_residual_not_one_raw_pixel_jump(self) -> None:
        controller = CameraVisualServoController(
            DockParams(**self.cfg["dock_params"]),
            **self.cfg["visual_servo"],
            camera_forward_m=0.375,
        )
        controller._coarse_yaw_verified = True
        controller._precision_axis_refreshed = True
        controller._near_axis_refreshed = True
        controller._final_rc_locked = True
        controller._final_rc_lock_count = controller.final_rc_lock_stable_steps
        controller._final_yaw_zero_locked = True
        controller._straight_axis_latched = True
        controller._straight_camera_x_filtered_m = 0.00005
        controller.phase = DockPhase.STRAIGHT_APPROACH
        observation = VisualDockObservation(
            base_distance_m=0.93,
            goal_distance_m=0.93,
            du_px=1.6,  # raw camera residual = 1.0 mm at Z=0.5 m, fx=800
            target_du_px=0.0,
            marker_pitch_rad=0.0,
            target_pitch_rad=0.0,
            fx_px=800.0,
            tag_depth_m=0.50,
            wall_distance_m=0.72,
            v=0.0,
            omega=0.0,
            visible=True,
            angle_reliable=True,
            fused_lateral_m=0.00005,
            fused_yaw_rad=0.0,
        )
        cmd = controller.command(observation)
        self.assertEqual(controller.phase, DockPhase.FINAL_HOLD)
        self.assertEqual(cmd, VelocityCommand(0.0, 0.0))


if __name__ == "__main__":
    unittest.main()
