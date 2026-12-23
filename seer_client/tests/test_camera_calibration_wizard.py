from __future__ import annotations

import json
import math
import sys
import unittest
from pathlib import Path

import numpy as np

SEER_CLIENT_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = SEER_CLIENT_ROOT.parent
for source in (SEER_CLIENT_ROOT / "src", REPO_ROOT / "adaptor"):
    if str(source) not in sys.path:
        sys.path.insert(0, str(source))

from seer_client.camera_calibration import (  # noqa: E402
    CalibrationStationaryFilter,
    combine_steps,
    estimate_step,
    infer_mount_from_aligned_sample,
    robust_mount_summary,
    sample_is_usable,
)
from seer_docking.geometry import camera_mount_transform, transform_from_xyz_rpy  # noqa: E402


class CameraCalibrationWizardTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cfg = json.loads((SEER_CLIENT_ROOT / "config" / "docking.json").read_text(encoding="utf-8"))
        cls.t_m_d = np.asarray(cfg["t_marker_dock"], dtype=float)
        cls.true_xyz = [0.375, 0.014, 0.620]
        cls.true_rpy = [0.4, -0.8, 1.2]
        cls.t_b_c = camera_mount_transform(cls.true_xyz, [math.radians(v) for v in cls.true_rpy])

    def _t_camera_marker(self, distance: float) -> np.ndarray:
        t_d_b = transform_from_xyz_rpy([distance, 0.0, 0.0], [0.0, 0.0, math.pi])
        t_m_b = self.t_m_d @ t_d_b
        t_b_m = np.linalg.inv(t_m_b)
        return np.linalg.inv(self.t_b_c) @ t_b_m

    def test_single_aligned_sample_recovers_mount(self) -> None:
        mount = infer_mount_from_aligned_sample(
            t_camera_marker=self._t_camera_marker(1.0),
            lidar_wall_distance_m=1.0,
            t_marker_dock=self.t_m_d,
        )
        for got, want in zip(mount["xyz_m"], self.true_xyz):
            self.assertAlmostEqual(got, want, places=6)
        for got, want in zip(mount["rpy_deg"], self.true_rpy):
            self.assertAlmostEqual(got, want, places=5)

    def _samples(self, distance: float, count: int = 40) -> list[dict]:
        result = []
        for i in range(count):
            # Tiny LiDAR/PnP-equivalent base-distance jitter.  The transforms
            # are generated at the same measured distance so the true mount is
            # still consistent, as it should be for a stationary sample burst.
            jitter = (i % 7 - 3) * 0.0004
            d = distance + jitter
            result.append({
                "tag_control_valid": True,
                "lidar_wall_distance_m": d,
                "seer_vx_mps": 0.0,
                "seer_w_rps": 0.0,
                "reprojection_error_px": 0.4,
                "wall_plane_rms_mm": 5.0,
                "pnp_t_camera_marker": self._t_camera_marker(d).tolist(),
            })
        return result

    def test_three_step_calibration_passes_and_matches_true_mount(self) -> None:
        steps = [
            estimate_step(self._samples(target), target_distance_m=target, t_marker_dock=self.t_m_d)
            for target in (0.7, 1.0, 1.5)
        ]
        self.assertTrue(all(step["accepted"] for step in steps))
        combined = combine_steps(steps, t_marker_dock=self.t_m_d)
        self.assertTrue(combined["accepted"])
        for got, want in zip(combined["mount"]["xyz_m"], self.true_xyz):
            self.assertAlmostEqual(got, want, places=5)
        for got, want in zip(combined["mount"]["rpy_deg"], self.true_rpy):
            self.assertAlmostEqual(got, want, places=4)
        self.assertLess(combined["residual_y_p95_mm"], 0.1)
        self.assertLess(combined["residual_yaw_p95_deg"], 0.01)

    def test_robust_summary_rejects_sparse_long_range_pnp_excursions(self) -> None:
        candidates = []
        for i in range(40):
            xyz = list(self.true_xyz)
            rpy = list(self.true_rpy)
            # Normal stationary quantisation/noise stays tiny.
            xyz[0] += (i % 5 - 2) * 0.0004
            xyz[1] += (i % 3 - 1) * 0.0003
            rpy[2] += (i % 5 - 2) * 0.03
            if i in {5, 14, 23, 32}:
                # Representative 1.5 m planar-PnP excursions: visible tag-centre
                # DU can remain stable while inferred Z / pitch briefly jumps.
                xyz[2] += 0.032
                rpy[1] += 1.85
            candidates.append({"xyz_m": xyz, "rpy_deg": rpy})

        summary = robust_mount_summary(candidates)
        self.assertTrue(summary["accepted"])
        self.assertEqual(summary["inlier_count"], 36)
        self.assertGreater(summary["pretrim_position_p95_mm"], 25.0)
        self.assertGreater(summary["pretrim_angle_p95_deg"], 1.5)
        self.assertLess(summary["position_p95_mm"], 5.0)
        self.assertLess(summary["angle_p95_deg"], 0.2)

    def test_robust_summary_does_not_hide_sustained_instability(self) -> None:
        candidates = []
        for i in range(40):
            xyz = list(self.true_xyz)
            rpy = list(self.true_rpy)
            # A large fraction of the burst wanders, so the robust gate must not
            # manufacture a passing result by discarding too much evidence.
            if i >= 20:
                xyz[2] += 0.032 + (i % 3) * 0.002
                rpy[1] += 1.85 + (i % 4) * 0.08
            candidates.append({"xyz_m": xyz, "rpy_deg": rpy})
        summary = robust_mount_summary(candidates)
        self.assertFalse(summary["accepted"])
        self.assertGreater(summary["position_span_max_mm"], 30.0)
        self.assertGreater(summary["angle_span_max_deg"], 2.0)


    def test_stationary_filter_ignores_velocity_spikes_when_pose_is_stable(self) -> None:
        filt = CalibrationStationaryFilter()
        result = None
        for i in range(10):
            result = filt.update({
                "preview_seq": i,
                "seer_vx_mps": 0.20,
                "seer_w_rps": 0.30,
                "seer_map_x_m": 12.000 + (i % 2) * 0.0004,
                "seer_map_y_m": -3.000 + (i % 3) * 0.0003,
                "seer_map_yaw_deg": 91.0 + (i % 2) * 0.03,
                "lidar_wall_distance_m": 0.701 + (i % 2) * 0.001,
            }, now=1000.0 + i * 0.1)
        self.assertIsNotNone(result)
        stationary, reason, vx, w = result
        self.assertTrue(stationary)
        self.assertIn("spike", reason)
        self.assertAlmostEqual(vx, 0.20)
        self.assertAlmostEqual(w, 0.30)

    def test_stationary_filter_rejects_real_pose_motion(self) -> None:
        filt = CalibrationStationaryFilter()
        result = None
        for i in range(10):
            result = filt.update({
                "preview_seq": i,
                "seer_vx_mps": 0.20,
                "seer_w_rps": 0.30,
                "seer_map_x_m": 12.0 + 0.018 * i,
                "seer_map_y_m": -3.0,
                "seer_map_yaw_deg": 91.0 + 0.8 * i,
                "lidar_wall_distance_m": 0.70 - 0.018 * i,
            }, now=2000.0 + i * 0.1)
        self.assertIsNotNone(result)
        stationary, reason, _vx, _w = result
        self.assertFalse(stationary)
        self.assertIn("pose 변화", reason)

    def test_explicit_stationary_verdict_overrides_raw_seer_spike(self) -> None:
        sample = self._samples(1.0, 1)[0]
        sample["seer_vx_mps"] = 0.20
        sample["seer_w_rps"] = 0.30
        sample["calibration_stationary"] = True
        usable, reason = sample_is_usable(sample, target_distance_m=1.0)
        self.assertTrue(usable, reason)

    def test_moving_frames_are_rejected(self) -> None:
        samples = self._samples(1.0)
        for sample in samples[:25]:
            sample["seer_vx_mps"] = 0.04
        with self.assertRaisesRegex(ValueError, "at least|only"):
            estimate_step(samples, target_distance_m=1.0, t_marker_dock=self.t_m_d)


if __name__ == "__main__":
    unittest.main()
