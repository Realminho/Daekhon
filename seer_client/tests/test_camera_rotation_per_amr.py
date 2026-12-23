from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from seer_docking.camera_source import CameraFrame, RotatedCameraSource, normalize_image_rotation_deg
from seer_client.docking_profiles import (
    load_docking_profile,
    merge_docking_profile,
    profile_from_base_config,
    save_docking_profile,
)


class _FakeCamera:
    has_depth = True
    camera_matrix = np.array([[100.0, 0.0, 1.0], [0.0, 200.0, 0.5], [0.0, 0.0, 1.0]])
    distortion = np.array([0.1, -0.02, 0.003, -0.004, 0.0])

    def read(self):
        color = np.arange(2 * 3 * 3, dtype=np.uint8).reshape(2, 3, 3)
        depth = np.arange(6, dtype=np.float32).reshape(2, 3)
        return CameraFrame(color, depth, 123.0)

    def close(self):
        pass


class CameraRotationTests(unittest.TestCase):
    def test_rotation_values_are_right_angle_only(self):
        for value in (0, 90, 180, 270, 360, -90):
            self.assertIn(normalize_image_rotation_deg(value), {0, 90, 180, 270})
        with self.assertRaises(ValueError):
            normalize_image_rotation_deg(45)

    def test_180_rotates_rgb_depth_and_intrinsics_together(self):
        src = RotatedCameraSource(_FakeCamera(), width=3, height=2, rotation_deg=180)
        frame = src.read()
        expected_depth = np.array([[5, 4, 3], [2, 1, 0]], dtype=np.float32)
        np.testing.assert_array_equal(frame.depth_m, expected_depth)
        self.assertEqual(frame.color_bgr.shape, (2, 3, 3))
        self.assertAlmostEqual(src.camera_matrix[0, 2], 1.0)
        self.assertAlmostEqual(src.camera_matrix[1, 2], 0.5)
        self.assertAlmostEqual(src.distortion.reshape(-1)[2], -0.003)
        self.assertAlmostEqual(src.distortion.reshape(-1)[3], 0.004)

    def test_90_swaps_image_shape_and_focal_axes(self):
        src = RotatedCameraSource(_FakeCamera(), width=3, height=2, rotation_deg=90)
        frame = src.read()
        self.assertEqual(frame.depth_m.shape, (3, 2))
        self.assertAlmostEqual(src.camera_matrix[0, 0], 200.0)
        self.assertAlmostEqual(src.camera_matrix[1, 1], 100.0)
        self.assertAlmostEqual(src.camera_matrix[0, 2], 0.5)
        self.assertAlmostEqual(src.camera_matrix[1, 2], 1.0)


class PerAmrProfileRotationTests(unittest.TestCase):
    def test_rotation_roundtrips_and_merges_per_robot(self):
        root = Path(__file__).resolve().parents[1]
        base = json.loads((root / "config" / "docking.json").read_text(encoding="utf-8"))
        profile = profile_from_base_config(base, robot_ip="192.168.1.40")
        profile["camera"]["rotation_deg"] = 0
        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "seer-docking-profile.json"
            save_docking_profile(path, profile, expected_robot_ip="192.168.1.40")
            loaded = load_docking_profile(path, expected_robot_ip="192.168.1.40")
            self.assertEqual(loaded["camera"]["rotation_deg"], 0)
            effective = merge_docking_profile(base, loaded)
            self.assertEqual(effective["camera"]["rotation_deg"], 0)
            self.assertEqual(base["camera"]["rotation_deg"], 180)


class ThreeMillimetreTargetTests(unittest.TestCase):
    def test_default_docking_target_is_coherent_with_three_mm_request(self):
        root = Path(__file__).resolve().parents[1]
        cfg = json.loads((root / "config" / "docking.json").read_text(encoding="utf-8"))
        vs = cfg["visual_servo"]
        self.assertLessEqual(vs["final_camera_x_tolerance_m"], 0.003)
        self.assertLessEqual(vs["final_latched_lateral_tolerance_m"], 0.003)
        self.assertLessEqual(vs["final_latched_yaw_tolerance_deg"], 0.15)
        self.assertLess(vs["straight_camera_x_deadband_m"], vs["final_camera_x_tolerance_m"])
        self.assertTrue(vs["forward_coupled_alignment_enabled"])


if __name__ == "__main__":
    unittest.main()

class WebUiRotationAndPreviewTests(unittest.TestCase):
    def test_webui_has_per_amr_rotation_control_and_robust_stream_reconnect(self):
        root = Path(__file__).resolve().parents[1]
        source = (root / "src" / "seer_client" / "webui.py").read_text(encoding="utf-8")
        self.assertIn('name="camera_rotation_deg"', source)
        self.assertIn('form.get("camera_rotation_deg", "0")', source)
        self.assertIn('first_frame_grace_s = 12.0', source)
        self.assertIn('img.addEventListener("error"', source)

    def test_terminal_success_allows_intentionally_disabled_post_yaw_refresh(self):
        root = Path(__file__).resolve().parents[1]
        source = (root / "src" / "seer_client" / "docking_action.py").read_text(encoding="utf-8")
        self.assertIn('(not world_axis_refresh_enabled)', source)
