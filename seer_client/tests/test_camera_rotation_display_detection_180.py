"""Regression tests: upside-down camera is corrected for both preview and marker analysis."""
from __future__ import annotations

import json
import unittest
from pathlib import Path

import numpy as np

from seer_docking.camera_source import CameraFrame, RotatedCameraSource


class _UpsideDownFakeCamera:
    has_depth = True
    camera_matrix = np.array([[290., 0., 159.5], [0., 290., 119.5], [0., 0., 1.]])
    distortion = np.zeros(5)

    def __init__(self, upside_down_bgr: np.ndarray):
        self.raw_bgr = upside_down_bgr

    def read(self) -> CameraFrame:
        depth = np.arange(self.raw_bgr.shape[0] * self.raw_bgr.shape[1], dtype=np.float32)
        return CameraFrame(self.raw_bgr, depth.reshape(self.raw_bgr.shape[:2]), 42.0)

    def close(self) -> None:
        pass


class RotateImageAndDetectionTests(unittest.TestCase):
    def test_default_docking_camera_rotation_is_180(self):
        root = Path(__file__).resolve().parents[1]
        cfg = json.loads((root / "config" / "docking.json").read_text(encoding="utf-8"))
        self.assertEqual(cfg["camera"]["rotation_deg"], 180)

    def test_corrected_rgb_and_depth_are_rotated_together(self):
        upright = np.arange(4 * 5 * 3, dtype=np.uint8).reshape(4, 5, 3)
        upside_down = np.rot90(upright, 2).copy()
        sensor = _UpsideDownFakeCamera(upside_down)
        rotated = RotatedCameraSource(sensor, width=5, height=4, rotation_deg=180)
        frame = rotated.read()
        np.testing.assert_array_equal(frame.color_bgr, upright)
        np.testing.assert_array_equal(frame.depth_m, np.rot90(np.arange(20).reshape(4, 5), 2))
        self.assertEqual(frame.timestamp_s, 42.0)

    def test_marker_detection_uses_corrected_rgb_and_calibrated_intrinsics(self):
        try:
            import cv2
        except ImportError:
            self.skipTest("OpenCV unavailable")
        if not hasattr(cv2, "aruco"):
            self.skipTest("opencv-contrib unavailable")
        from seer_docking.vision import SquareMarkerPoseDetector

        dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        marker = cv2.aruco.generateImageMarker(dic, 4, 94)
        upright = np.full((240, 320, 3), 255, dtype=np.uint8)
        upright[70:164, 110:204] = cv2.cvtColor(marker, cv2.COLOR_GRAY2BGR)
        raw = np.rot90(upright, 2).copy()
        camera = RotatedCameraSource(_UpsideDownFakeCamera(raw), width=320, height=240, rotation_deg=180)
        frame = camera.read()
        np.testing.assert_array_equal(frame.color_bgr, upright)
        detector = SquareMarkerPoseDetector(
            camera.camera_matrix, camera.distortion, 0.04, 4, "DICT_4X4_50"
        )
        found = detector.detect(frame.color_bgr)
        self.assertIsNotNone(found, "rotated RGB must be the marker detection input")
        self.assertTrue(float(found.t_camera_marker[2, 3]) > 0.0)

    def test_ui_explains_rotation_affects_display_depth_and_detection(self):
        root = Path(__file__).resolve().parents[1]
        content = (root / "src" / "seer_client" / "webui.py").read_text(encoding="utf-8")
        self.assertIn('name="camera_rotation_deg"', content)
        self.assertIn('RGB 표시와 Depth 영상, ArUco/AprilTag 검출', content)


if __name__ == "__main__":
    unittest.main()
