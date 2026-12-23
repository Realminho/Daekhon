from __future__ import annotations

import json
import math
from pathlib import Path
import unittest

import numpy as np

from seer_client.docking_action import (
    DockingSessionRecorder,
    LidarChassisClearance,
    _lidar_chassis_clearance,
    _turn_sweep_obstacle,
)
from seer_docking.controller import DockPhase
from seer_docking.model import DockParams
from seer_docking.visual_servo import CameraVisualServoController, VisualDockObservation


ROOT = Path(__file__).resolve().parents[1]


def observation(*, distance: float = 1.50, depth: float = 1.10,
                lateral: float = 0.0, yaw_deg: float = 0.0,
                v: float = 0.0, omega: float = 0.0) -> VisualDockObservation:
    return VisualDockObservation(
        base_distance_m=distance,
        goal_distance_m=0.93,
        du_px=0.0,
        target_du_px=0.0,
        marker_pitch_rad=0.0,
        target_pitch_rad=0.0,
        fx_px=600.0,
        tag_depth_m=depth,
        v=v,
        omega=omega,
        visible=True,
        angle_reliable=True,
        fused_lateral_m=lateral,
        fused_yaw_rad=math.radians(yaw_deg),
    )


class NarrowPassageDockingTests(unittest.TestCase):
    def setUp(self) -> None:
        cfg = json.loads((ROOT / 'config' / 'docking.json').read_text(encoding='utf-8'))
        self.cfg = cfg
        self.controller = CameraVisualServoController(
            DockParams(**cfg['dock_params']),
            **cfg['visual_servo'],
            camera_forward_m=0.375,
        )

    def test_clockwise_turn_checks_left_front_and_right_rear(self) -> None:
        c = LidarChassisClearance(
            front_left_m=0.11,
            front_right_m=0.50,
            rear_left_m=0.60,
            rear_right_m=0.08,
            front_left_x_m=0.45,
            front_left_y_m=0.36,
            rear_right_x_m=-0.44,
            rear_right_y_m=-0.35,
        )
        clearance, zone, x, y = _turn_sweep_obstacle(c, -0.05)
        self.assertAlmostEqual(clearance, 0.08)
        self.assertEqual(zone, 'RIGHT_REAR')
        self.assertAlmostEqual(x or 0.0, -0.44)
        self.assertAlmostEqual(y or 0.0, -0.35)

    def test_counterclockwise_turn_uses_mirrored_corners(self) -> None:
        c = LidarChassisClearance(
            front_left_m=0.03,       # must be ignored for CCW
            front_right_m=0.12,
            rear_left_m=0.09,
            rear_right_m=0.02,       # must be ignored for CCW
            rear_left_x_m=-0.43,
            rear_left_y_m=0.34,
        )
        clearance, zone, x, y = _turn_sweep_obstacle(c, +0.05)
        self.assertAlmostEqual(clearance, 0.09)
        self.assertEqual(zone, 'LEFT_REAR')
        self.assertAlmostEqual(x or 0.0, -0.43)
        self.assertAlmostEqual(y or 0.0, 0.34)

    def test_lidar_clearance_is_measured_from_chassis_not_sensor_origin(self) -> None:
        # Base pose is identity.  Body is x[-0.4,+0.4], y[-0.3,+0.3].
        # LF point is 5 cm to the left of the physical front-left corner;
        # forward point is 60 cm in front of the bumper.
        points = [
            [0.40, 0.35],
            [1.00, 0.00],
            [-0.42, -0.36],
            [0.00, 0.00],  # self return: ignored
        ]
        c = _lidar_chassis_clearance(
            points,
            (0.0, 0.0, 0.0),
            chassis_head_m=0.4,
            chassis_tail_m=0.4,
            chassis_width_m=0.6,
            forward_side_margin_m=0.02,
        )
        self.assertAlmostEqual(c.front_left_m, 0.05, places=6)
        self.assertAlmostEqual(c.rear_right_m, math.hypot(0.02, 0.06), places=6)
        self.assertAlmostEqual(c.forward_m, 0.60, places=6)
        self.assertEqual(c.nearest_zone, 'LEFT_FRONT')

    def test_small_initial_axis_error_merges_forward_instead_of_in_place_turn(self) -> None:
        self.controller.phase = DockPhase.VISION_APPROACH
        cmd = self.controller.command(observation(lateral=0.095, yaw_deg=1.0))
        self.assertEqual(self.controller.phase, DockPhase.CENTERLINE_DRIVE)
        self.assertTrue(self.controller._direct_centerline_active)
        self.assertGreater(cmd.v, 0.0)
        self.assertLessEqual(abs(cmd.omega), self.controller.direct_centerline_omega_limit_rps + 1e-12)

    def test_large_initial_axis_error_keeps_original_intercept_sequence(self) -> None:
        self.controller.phase = DockPhase.VISION_APPROACH
        cmd = self.controller.command(observation(lateral=0.12, yaw_deg=1.0))
        self.assertFalse(self.controller._direct_centerline_active)
        # A 12 cm offset is above the user's 10 cm small-error envelope.
        # The legacy planner is free to choose turn/drive/recovery, but the
        # special direct-merge latch must remain off.
        self.assertLess(self.controller.direct_centerline_max_lateral_m, 0.12)

    def test_direct_merge_still_requires_one_mm_stationary_handoff(self) -> None:
        self.controller.phase = DockPhase.VISION_APPROACH
        self.controller.command(observation(lateral=0.080, yaw_deg=1.0))
        self.assertTrue(self.controller._direct_centerline_active)
        cmd = None
        # Verification uses a 7-sample robust median, so feed enough settled
        # sub-mm samples for the historical 8 cm value to age out.
        for _ in range(7):
            cmd = self.controller.command(observation(lateral=0.0008, yaw_deg=1.0, v=0.0, omega=0.0))
            if self.controller.phase == DockPhase.CENTERLINE_HOLD:
                break
        assert cmd is not None
        self.assertEqual((cmd.v, cmd.omega), (0.0, 0.0))
        self.assertEqual(self.controller.phase, DockPhase.CENTERLINE_HOLD)
        self.assertFalse(self.controller.centerline_verified)
        self.assertFalse(self.controller._direct_centerline_active)

    def test_recording_frame_contains_camera_and_tracking_panel_with_block_marker(self) -> None:
        recorder = DockingSessionRecorder(
            Path('/tmp'),
            session_id='unit-test',
            started_at=100.0,
            robot_ip='192.168.192.5',
            action_id='seerCameraDock-001',
            run_mode='LIVE',
            config={'enabled': False, 'video_fps': 10.0},
        )
        frame = np.zeros((240, 320, 3), dtype=np.uint8)
        fields = {
            'frame_updated_at': recorder.started_at + 1.0,
            'phase': 'CENTERLINE_TURN',
            'tag_visible': True,
            'tag_control_valid': True,
            'axis_distance_m': 1.20,
            'axis_error_m': 0.04,
            'yaw_error_deg': -10.0,
            'chassis_head_m': 0.4225,
            'chassis_tail_m': 0.4225,
            'chassis_width_m': 0.585,
            'blocked': True,
            'blocked_obstacle_zone': 'LEFT_FRONT',
            'blocked_obstacle_x_m': 0.45,
            'blocked_obstacle_y_m': 0.34,
            'lidar_front_left_clearance_m': 0.08,
            'lidar_front_right_clearance_m': 0.50,
            'lidar_rear_left_clearance_m': 0.50,
            'lidar_rear_right_clearance_m': 0.10,
            'lidar_forward_clearance_m': 0.70,
            'narrow_escape_active': True,
            'narrow_escape_zone': 'LEFT_FRONT',
            'narrow_escape_distance_m': 0.03,
        }
        annotated = recorder._annotate_record_frame(frame, fields)
        self.assertEqual(annotated.shape, (380, 820, 3))
        self.assertGreater(int(annotated[:, 320:, :].sum()), 0)
        fields2 = dict(fields)
        fields2['axis_distance_m'] = 1.17
        fields2['axis_error_m'] = 0.035
        recorder._annotate_record_frame(frame, fields2)
        self.assertGreaterEqual(len(recorder._tracking_trail), 2)

    def test_narrow_passage_config_is_conservative_and_bounded(self) -> None:
        self.assertAlmostEqual(self.cfg['visual_servo']['direct_centerline_max_lateral_m'], 0.10)
        c = self.cfg['narrow_passage']
        self.assertTrue(c['enabled'])
        self.assertLessEqual(c['escape_forward_mps'], 0.03)
        self.assertGreaterEqual(c['escape_min_distance_m'], 0.03)
        self.assertLessEqual(c['escape_max_distance_m'], 0.12)
        self.assertLessEqual(c['escape_max_total_distance_m'], 0.35)
        self.assertLessEqual(c['escape_max_attempts'], 5)
        self.assertLessEqual(c['escape_max_time_s'], 3.0)
        self.assertGreater(c['corner_release_clearance_m'], c['corner_trigger_clearance_m'])
        self.assertGreater(c['forward_min_clearance_m'], c['corner_trigger_clearance_m'])


if __name__ == '__main__':
    unittest.main()
