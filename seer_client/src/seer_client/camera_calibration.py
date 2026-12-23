"""Assisted RealSense-to-AMR extrinsic calibration for Camera Docking.

The wizard deliberately keeps the robot stationary.  The operator places the
AMR rotation centre on the physical marker centreline and points the chassis at
the marker.  At several wall distances we combine:

* OpenCV AprilTag PnP ``T_C_M`` (marker -> camera), and
* LiDAR wall distance from the AMR rotation centre.

With the known fixed marker/dock transform this is enough to infer ``T_B_C``
(camera -> AMR/base) for each frame.  Robust medians across frames and across
several distances reject placement jitter/outliers before a candidate mount is
allowed to be saved.
"""
from __future__ import annotations

import math
from typing import Any, Iterable, Mapping, Sequence

import numpy as np

from seer_docking.geometry import base_pose_in_dock, transform_from_xyz_rpy, wrap_angle

CALIBRATION_SCHEMA = 1
DEFAULT_TARGETS_M: tuple[float, ...] = (0.70, 1.00, 1.50)
MIN_VALID_SAMPLES = 20
CALIB_STATIONARY_LINEAR_MPS = 0.035
CALIB_STATIONARY_ANGULAR_RPS = 0.035

# SEER STATE can report one-frame (and occasionally short repeated) velocity
# spikes even while the chassis is physically motionless.  Calibration must not
# confuse those transport/state glitches with real robot motion.  Use pose/wall
# stability as the primary stationary evidence once a short window is available.
CALIB_STATIONARY_WINDOW_S = 1.20
CALIB_STATIONARY_MIN_SPAN_S = 0.55
CALIB_STATIONARY_POSE_SPAN_M = 0.012
CALIB_STATIONARY_YAW_SPAN_DEG = 0.60
CALIB_STATIONARY_WALL_SPAN_M = 0.025


def _finite_float(value: Any) -> float | None:
    try:
        result = float(value)
    except (TypeError, ValueError):
        return None
    return result if math.isfinite(result) else None


class CalibrationStationaryFilter:
    """Debounce SEER velocity spikes with map-pose/wall stability.

    Low raw velocity is accepted immediately (subject to the manual-settle
    interlock).  High raw velocity is *not* trusted by itself: when a recent
    window shows the AMR map pose and LiDAR wall distance are stable, the sample
    is treated as stationary and the spike is reported only as a diagnostic.
    Conversely, measurable pose motion always wins and keeps calibration gated.
    """

    def __init__(
        self,
        *,
        window_s: float = CALIB_STATIONARY_WINDOW_S,
        min_span_s: float = CALIB_STATIONARY_MIN_SPAN_S,
        pose_span_m: float = CALIB_STATIONARY_POSE_SPAN_M,
        yaw_span_deg: float = CALIB_STATIONARY_YAW_SPAN_DEG,
        wall_span_m: float = CALIB_STATIONARY_WALL_SPAN_M,
    ) -> None:
        self.window_s = max(0.5, float(window_s))
        self.min_span_s = max(0.2, min(float(min_span_s), self.window_s))
        self.pose_span_m = max(0.001, float(pose_span_m))
        self.yaw_span_deg = max(0.05, float(yaw_span_deg))
        self.wall_span_m = max(0.002, float(wall_span_m))
        self._history: list[dict[str, float | str | None]] = []
        self._last_token: str | None = None

    @staticmethod
    def _token(live: Mapping[str, Any]) -> str:
        seq = live.get("preview_seq")
        stamp = live.get("frame_updated_at", live.get("updated_at"))
        return f"{seq!r}:{stamp!r}"

    def reset(self) -> None:
        self._history.clear()
        self._last_token = None

    def update(
        self,
        live: Mapping[str, Any],
        *,
        manual_recent: bool = False,
        now: float | None = None,
    ) -> tuple[bool, str, float, float]:
        now_s = float(now if now is not None else 0.0)
        if not math.isfinite(now_s) or now_s <= 0.0:
            import time as _time

            now_s = _time.time()

        vx_raw = _finite_float(live.get("seer_vx_mps"))
        w_raw = _finite_float(live.get("seer_w_rps"))
        vx = abs(vx_raw) if vx_raw is not None else float("inf")
        w = abs(w_raw) if w_raw is not None else float("inf")

        token = self._token(live)
        if token != self._last_token:
            self._last_token = token
            self._history.append({
                "t": now_s,
                "x": _finite_float(live.get("seer_map_x_m")),
                "y": _finite_float(live.get("seer_map_y_m")),
                "yaw": _finite_float(live.get("seer_map_yaw_deg")),
                "wall": _finite_float(live.get("lidar_wall_distance_m")),
            })
        cutoff = now_s - self.window_s
        self._history = [row for row in self._history if float(row.get("t") or 0.0) >= cutoff]

        if manual_recent:
            return False, "수동조작 후 정지 안정화 대기", vx, w

        pose_rows = [
            row for row in self._history
            if row.get("x") is not None and row.get("y") is not None and row.get("yaw") is not None
        ]
        pose_ready = False
        pose_stable = False
        pos_span = float("inf")
        yaw_span = float("inf")
        wall_span = float("nan")
        if len(pose_rows) >= 4:
            span_s = float(pose_rows[-1]["t"]) - float(pose_rows[0]["t"])
            pose_ready = span_s >= self.min_span_s
            if pose_ready:
                xs = [float(row["x"]) for row in pose_rows]
                ys = [float(row["y"]) for row in pose_rows]
                yaws = [float(row["yaw"]) for row in pose_rows]
                pos_span = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
                ref = yaws[0]
                yaw_offsets = [math.degrees(wrap_angle(math.radians(v - ref))) for v in yaws]
                yaw_span = max(yaw_offsets) - min(yaw_offsets)
                walls = [float(row["wall"]) for row in pose_rows if row.get("wall") is not None]
                wall_ok = True
                if len(walls) >= 3:
                    wall_span = max(walls) - min(walls)
                    wall_ok = wall_span <= self.wall_span_m
                pose_stable = pos_span <= self.pose_span_m and yaw_span <= self.yaw_span_deg and wall_ok

        if pose_ready:
            if pose_stable:
                diagnostic = f"pose 안정 Δ={pos_span*1000.0:.1f} mm / {yaw_span:.2f}°"
                if math.isfinite(wall_span):
                    diagnostic += f" · wall Δ={wall_span*1000.0:.1f} mm"
                if vx > CALIB_STATIONARY_LINEAR_MPS or w > CALIB_STATIONARY_ANGULAR_RPS:
                    diagnostic += f" · SEER 속도 spike 무시 v={vx:.3f}, w={w:.3f}"
                return True, f"정지 확인 · {diagnostic}", vx, w
            return False, f"실제 pose 변화 감지 Δ={pos_span*1000.0:.1f} mm / {yaw_span:.2f}°", vx, w

        velocity_ok = (
            math.isfinite(vx)
            and math.isfinite(w)
            and vx <= CALIB_STATIONARY_LINEAR_MPS
            and w <= CALIB_STATIONARY_ANGULAR_RPS
        )
        if velocity_ok:
            return True, "정지 확인 · SEER 저속", vx, w
        if not math.isfinite(vx) or not math.isfinite(w):
            return False, "SEER 속도/pose 안정성 대기", vx, w
        return False, f"SEER 속도 spike 확인 중 v={vx:.3f}, w={w:.3f} · pose 안정성 누적 중", vx, w

# Same optical-axis convention used by seer_docking.geometry.camera_mount_transform.
_OPTICAL_TO_FORWARD = np.eye(4, dtype=float)
_OPTICAL_TO_FORWARD[:3, :3] = np.array(
    [[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]],
    dtype=float,
)


def _matrix4(value: Any, *, field: str) -> np.ndarray:
    matrix = np.asarray(value, dtype=float)
    if matrix.shape != (4, 4) or not np.all(np.isfinite(matrix)):
        raise ValueError(f"{field} must be a finite 4x4 matrix")
    return matrix


def _rpy_from_rotation(rotation: np.ndarray) -> tuple[float, float, float]:
    """Extract fixed-axis XYZ roll/pitch/yaw from Rz(yaw)Ry(pitch)Rx(roll)."""

    r = np.asarray(rotation, dtype=float)
    if r.shape != (3, 3) or not np.all(np.isfinite(r)):
        raise ValueError("rotation must be a finite 3x3 matrix")
    sy = float(np.clip(-r[2, 0], -1.0, 1.0))
    pitch = math.asin(sy)
    cp = math.cos(pitch)
    if abs(cp) > 1e-7:
        roll = math.atan2(float(r[2, 1]), float(r[2, 2]))
        yaw = math.atan2(float(r[1, 0]), float(r[0, 0]))
    else:
        # Gimbal lock is not expected for a forward-facing docking camera, but
        # return a deterministic solution rather than exploding the wizard.
        roll = 0.0
        yaw = math.atan2(float(-r[0, 1]), float(r[1, 1]))
    return roll, pitch, yaw


def mount_from_t_base_camera(t_base_camera: np.ndarray) -> dict[str, list[float]]:
    """Convert T_B_C into the WebUI ``camera_mount`` housing convention."""

    t_b_c = _matrix4(t_base_camera, field="t_base_camera")
    housing = t_b_c @ np.linalg.inv(_OPTICAL_TO_FORWARD)
    roll, pitch, yaw = _rpy_from_rotation(housing[:3, :3])
    return {
        "xyz_m": [float(v) for v in housing[:3, 3]],
        "rpy_deg": [math.degrees(roll), math.degrees(pitch), math.degrees(yaw)],
    }


def t_base_camera_from_mount(mount: Mapping[str, Any]) -> np.ndarray:
    xyz = list(mount.get("xyz_m", (0.0, 0.0, 0.0)))
    rpy = list(mount.get("rpy_deg", (0.0, 0.0, 0.0)))
    if len(xyz) != 3 or len(rpy) != 3:
        raise ValueError("camera mount xyz/rpy must each contain three values")
    housing = transform_from_xyz_rpy(xyz, [math.radians(float(v)) for v in rpy])
    return housing @ _OPTICAL_TO_FORWARD


def infer_mount_from_aligned_sample(
    *,
    t_camera_marker: Any,
    lidar_wall_distance_m: float,
    t_marker_dock: Any,
) -> dict[str, list[float]]:
    """Infer one camera mount from a stationary centreline-aligned frame.

    The operator supplies the missing lateral truth by physically placing the
    AMR rotation centre on the marker centreline and facing the chassis toward
    the marker.  LiDAR supplies the actual base-to-wall distance, so the wizard
    never treats the camera's own depth estimate as its ground truth.
    """

    t_c_m = _matrix4(t_camera_marker, field="t_camera_marker")
    t_m_d = _matrix4(t_marker_dock, field="t_marker_dock")
    distance = float(lidar_wall_distance_m)
    if not math.isfinite(distance) or not 0.30 <= distance <= 4.0:
        raise ValueError("lidar wall distance is outside calibration range")

    # Perfectly aligned base in dock coordinates: rotation centre lies on y=0,
    # +X chassis points toward the marker, hence dock-frame base yaw is pi.
    t_d_b = transform_from_xyz_rpy([distance, 0.0, 0.0], [0.0, 0.0, math.pi])
    t_m_b = t_m_d @ t_d_b
    t_b_m = np.linalg.inv(t_m_b)
    t_b_c = t_b_m @ np.linalg.inv(t_c_m)
    return mount_from_t_base_camera(t_b_c)


def _circular_median_deg(values: Sequence[float]) -> float:
    if not values:
        raise ValueError("empty angle list")
    radians = np.radians(np.asarray(values, dtype=float))
    reference = math.atan2(float(np.mean(np.sin(radians))), float(np.mean(np.cos(radians))))
    unwrapped = np.asarray([reference + wrap_angle(float(v) - reference) for v in radians], dtype=float)
    return math.degrees(float(np.median(unwrapped)))


def _angle_delta_deg(value: float, reference: float) -> float:
    return math.degrees(wrap_angle(math.radians(float(value) - float(reference))))


def _mad_sigma(values: np.ndarray) -> float:
    values = np.asarray(values, dtype=float)
    if values.size == 0:
        return 0.0
    med = float(np.median(values))
    mad = float(np.median(np.abs(values - med)))
    return 1.4826 * mad


def robust_mount_summary(candidates: Sequence[Mapping[str, Any]]) -> dict[str, Any]:
    if len(candidates) < MIN_VALID_SAMPLES:
        raise ValueError(f"at least {MIN_VALID_SAMPLES} valid calibration samples are required")
    rows = []
    for candidate in candidates:
        xyz = list(candidate.get("xyz_m", ()))
        rpy = list(candidate.get("rpy_deg", ()))
        if len(xyz) != 3 or len(rpy) != 3:
            continue
        row = np.asarray([*xyz, *rpy], dtype=float)
        if np.all(np.isfinite(row)):
            rows.append(row)
    if len(rows) < MIN_VALID_SAMPLES:
        raise ValueError(f"only {len(rows)} finite calibration samples remain")
    arr = np.vstack(rows)

    # First pass removes unmistakable PnP flips / stale LiDAR frames.  This is
    # deliberately broad; a second adaptive MAD pass below handles the smaller
    # long-range PnP excursions that used to inflate the 1.50 m p95 while the
    # visible DU remained stable.
    centre_xyz = np.median(arr[:, :3], axis=0)
    centre_rpy = np.asarray([_circular_median_deg(arr[:, 3 + i].tolist()) for i in range(3)], dtype=float)
    raw_pos_error = np.linalg.norm(arr[:, :3] - centre_xyz, axis=1)
    raw_ang_delta = np.asarray([
        [_angle_delta_deg(row[3 + i], centre_rpy[i]) for i in range(3)]
        for row in arr
    ], dtype=float)
    raw_ang_error = np.max(np.abs(raw_ang_delta), axis=1)
    pretrim_pos_p95 = float(np.percentile(raw_pos_error, 95))
    pretrim_ang_p95 = float(np.percentile(raw_ang_error, 95))

    broad_keep = (raw_pos_error <= 0.040) & (raw_ang_error <= 3.0)
    broad_indices = np.flatnonzero(broad_keep)
    broad = arr[broad_keep]
    if len(broad) < MIN_VALID_SAMPLES:
        raise ValueError(
            f"calibration samples are not stable enough ({len(broad)}/{len(arr)} broad inliers)"
        )

    # Adaptive per-axis trimming.  Planar AprilTag pose at 1.5 m can produce a
    # handful of moderate Z / pitch-yaw excursions even when tag-centre DU is
    # visually rock solid.  A median/MAD gate rejects only those sparse frames
    # while keeping the final acceptance limits unchanged (25 mm / 1.5 deg).
    broad_xyz = np.median(broad[:, :3], axis=0)
    broad_rpy = np.asarray([_circular_median_deg(broad[:, 3 + i].tolist()) for i in range(3)], dtype=float)
    xyz_delta = np.abs(broad[:, :3] - broad_xyz)
    rpy_signed = np.asarray([
        [_angle_delta_deg(row[3 + i], broad_rpy[i]) for i in range(3)]
        for row in broad
    ], dtype=float)
    rpy_delta = np.abs(rpy_signed)

    xyz_sigma = np.asarray([_mad_sigma(broad[:, i]) for i in range(3)], dtype=float)
    rpy_sigma = np.asarray([_mad_sigma(rpy_signed[:, i]) for i in range(3)], dtype=float)
    # Floors avoid a zero-MAD data set rejecting harmless quantisation noise;
    # caps ensure the outlier gate can never become looser than the actual p95
    # acceptance limits.
    xyz_gate = np.minimum(0.025, np.maximum(0.006, 4.0 * xyz_sigma))
    rpy_gate = np.minimum(1.5, np.maximum(0.35, 4.0 * rpy_sigma))
    adaptive_keep = np.all(xyz_delta <= xyz_gate, axis=1) & np.all(rpy_delta <= rpy_gate, axis=1)
    final_indices = broad_indices[adaptive_keep]
    trimmed = broad[adaptive_keep]

    min_inliers = max(MIN_VALID_SAMPLES, int(math.ceil(0.70 * len(arr))))
    if len(trimmed) < min_inliers:
        raise ValueError(
            f"calibration samples are not stable enough ({len(trimmed)}/{len(arr)} robust inliers; "
            f"need at least {min_inliers})"
        )

    xyz = np.median(trimmed[:, :3], axis=0)
    rpy = np.asarray([_circular_median_deg(trimmed[:, 3 + i].tolist()) for i in range(3)], dtype=float)
    xyz_abs = np.abs(trimmed[:, :3] - xyz)
    rpy_signed_final = np.asarray([
        [_angle_delta_deg(row[3 + i], rpy[i]) for i in range(3)]
        for row in trimmed
    ], dtype=float)
    rpy_abs = np.abs(rpy_signed_final)
    pos_radial = np.linalg.norm(trimmed[:, :3] - xyz, axis=1)
    angle_abs = np.max(rpy_abs, axis=1)

    pos_axis_p95 = np.percentile(xyz_abs, 95, axis=0)
    ang_axis_p95 = np.percentile(rpy_abs, 95, axis=0)
    pos_axis_span = np.ptp(trimmed[:, :3], axis=0)
    ang_axis_span = np.ptp(rpy_signed_final, axis=0)
    pos_p95 = float(np.percentile(pos_radial, 95)) if len(pos_radial) else float("inf")
    ang_p95 = float(np.percentile(angle_abs, 95)) if len(angle_abs) else float("inf")
    # p95 alone can hide a two-cluster burst because the median sits between
    # both clusters.  Keep an independent span gate so sustained pose switching
    # never gets mistaken for sparse outliers.
    pos_span_max = float(np.max(pos_axis_span))
    ang_span_max = float(np.max(ang_axis_span))
    accepted = bool(
        pos_p95 <= 0.025
        and ang_p95 <= 1.5
        and pos_span_max <= 0.030
        and ang_span_max <= 2.0
    )

    pos_names = ("X", "Y", "Z")
    ang_names = ("Roll", "Pitch", "Yaw")
    dominant_pos = pos_names[int(np.argmax(pos_axis_p95))]
    dominant_ang = ang_names[int(np.argmax(ang_axis_p95))]
    return {
        "mount": {
            "xyz_m": [round(float(v), 6) for v in xyz],
            "rpy_deg": [round(float(v), 4) for v in rpy],
        },
        "sample_count": int(len(arr)),
        "inlier_count": int(len(trimmed)),
        "outlier_count": int(len(arr) - len(trimmed)),
        "inlier_ratio": round(float(len(trimmed)) / float(len(arr)), 3),
        "position_p95_mm": round(pos_p95 * 1000.0, 2),
        "angle_p95_deg": round(ang_p95, 3),
        "pretrim_position_p95_mm": round(pretrim_pos_p95 * 1000.0, 2),
        "pretrim_angle_p95_deg": round(pretrim_ang_p95, 3),
        "position_axis_p95_mm": {
            "x": round(float(pos_axis_p95[0]) * 1000.0, 2),
            "y": round(float(pos_axis_p95[1]) * 1000.0, 2),
            "z": round(float(pos_axis_p95[2]) * 1000.0, 2),
        },
        "angle_axis_p95_deg": {
            "roll": round(float(ang_axis_p95[0]), 3),
            "pitch": round(float(ang_axis_p95[1]), 3),
            "yaw": round(float(ang_axis_p95[2]), 3),
        },
        "position_axis_span_mm": {
            "x": round(float(pos_axis_span[0]) * 1000.0, 2),
            "y": round(float(pos_axis_span[1]) * 1000.0, 2),
            "z": round(float(pos_axis_span[2]) * 1000.0, 2),
        },
        "angle_axis_span_deg": {
            "roll": round(float(ang_axis_span[0]), 3),
            "pitch": round(float(ang_axis_span[1]), 3),
            "yaw": round(float(ang_axis_span[2]), 3),
        },
        "position_span_max_mm": round(pos_span_max * 1000.0, 2),
        "angle_span_max_deg": round(ang_span_max, 3),
        "dominant_position_axis": dominant_pos,
        "dominant_angle_axis": dominant_ang,
        "trim_gate_xyz_mm": [round(float(v) * 1000.0, 2) for v in xyz_gate],
        "trim_gate_rpy_deg": [round(float(v), 3) for v in rpy_gate],
        "inlier_indices": [int(v) for v in final_indices.tolist()],
        "accepted": accepted,
    }


def sample_is_usable(sample: Mapping[str, Any], *, target_distance_m: float) -> tuple[bool, str]:
    if not bool(sample.get("tag_control_valid", False)):
        return False, "tag invalid"
    try:
        wall = float(sample.get("lidar_wall_distance_m"))
        vx = abs(float(sample.get("seer_vx_mps", 0.0) or 0.0))
        w = abs(float(sample.get("seer_w_rps", 0.0) or 0.0))
        reproj = float(sample.get("reprojection_error_px", 0.0) or 0.0)
        wall_rms = float(sample.get("wall_plane_rms_mm", 0.0) or 0.0)
        matrix = np.asarray(sample.get("pnp_t_camera_marker"), dtype=float)
    except (TypeError, ValueError):
        return False, "numeric field invalid"
    if matrix.shape != (4, 4) or not np.all(np.isfinite(matrix)):
        return False, "PnP transform unavailable"
    if not math.isfinite(wall) or abs(wall - float(target_distance_m)) > 0.22:
        return False, "outside target distance window"
    explicit_stationary = sample.get("calibration_stationary")
    if explicit_stationary is False:
        return False, "AMR is moving"
    # When the WebUI stationary filter explicitly verified a stable map pose,
    # do not reject the same frame again because of a known SEER velocity spike.
    # Legacy/offline samples without that verdict still use the raw-speed gate.
    if explicit_stationary is not True and (
        vx > CALIB_STATIONARY_LINEAR_MPS or w > CALIB_STATIONARY_ANGULAR_RPS
    ):
        return False, "AMR is moving"
    if math.isfinite(reproj) and reproj > 2.5:
        return False, "reprojection error high"
    if math.isfinite(wall_rms) and wall_rms > 25.0:
        return False, "LiDAR wall fit unstable"
    return True, "ok"


def estimate_step(
    samples: Sequence[Mapping[str, Any]],
    *,
    target_distance_m: float,
    t_marker_dock: Any,
) -> dict[str, Any]:
    candidates: list[dict[str, list[float]]] = []
    raw_kept: list[dict[str, Any]] = []
    rejected: dict[str, int] = {}
    for sample in samples:
        if not isinstance(sample, Mapping):
            rejected["invalid sample"] = rejected.get("invalid sample", 0) + 1
            continue
        usable, reason = sample_is_usable(sample, target_distance_m=target_distance_m)
        if not usable:
            rejected[reason] = rejected.get(reason, 0) + 1
            continue
        try:
            candidate = infer_mount_from_aligned_sample(
                t_camera_marker=sample.get("pnp_t_camera_marker"),
                lidar_wall_distance_m=float(sample.get("lidar_wall_distance_m")),
                t_marker_dock=t_marker_dock,
            )
        except (ValueError, np.linalg.LinAlgError):
            rejected["transform solve failed"] = rejected.get("transform solve failed", 0) + 1
            continue
        candidates.append(candidate)
        raw_kept.append({
            "wall_distance_m": round(float(sample.get("lidar_wall_distance_m")), 6),
            "t_camera_marker": np.asarray(sample.get("pnp_t_camera_marker"), dtype=float).round(8).tolist(),
        })
    summary = robust_mount_summary(candidates)
    inlier_indices = list(summary.pop("inlier_indices", range(len(raw_kept))))
    robust_frames = [raw_kept[i] for i in inlier_indices if 0 <= int(i) < len(raw_kept)]
    summary.update({
        "target_distance_m": round(float(target_distance_m), 3),
        "raw_sample_count": int(len(samples)),
        "rejected": rejected,
        # Final cross-distance validation must use the same robust inlier set.
        # Otherwise the exact PnP frames rejected here could re-enter later and
        # make combine_steps fail even though the per-step estimate passed.
        "frames": robust_frames,
        "robust_frame_count": int(len(robust_frames)),
    })
    return summary


def combine_steps(steps: Sequence[Mapping[str, Any]], *, t_marker_dock: Any) -> dict[str, Any]:
    accepted_steps = [step for step in steps if isinstance(step, Mapping) and bool(step.get("accepted"))]
    if len(accepted_steps) < len(DEFAULT_TARGETS_M):
        raise ValueError("all calibration distance steps must pass before combining")

    # Weight each distance by its robust per-step estimate rather than by camera
    # frame count, so one distance cannot dominate merely because it delivered
    # more frames.
    mounts = [step.get("mount", {}) for step in accepted_steps]
    xyz_rows = np.asarray([list(m.get("xyz_m", (0.0, 0.0, 0.0))) for m in mounts], dtype=float)
    rpy_rows = np.asarray([list(m.get("rpy_deg", (0.0, 0.0, 0.0))) for m in mounts], dtype=float)
    if xyz_rows.shape[1:] != (3,) or rpy_rows.shape[1:] != (3,):
        raise ValueError("calibration step mount is malformed")
    xyz = np.median(xyz_rows, axis=0)
    rpy = np.asarray([_circular_median_deg(rpy_rows[:, i].tolist()) for i in range(3)], dtype=float)
    candidate = {"xyz_m": [float(v) for v in xyz], "rpy_deg": [float(v) for v in rpy]}

    step_pos_spread = max(float(np.linalg.norm(row - xyz)) for row in xyz_rows)
    step_ang_spread = max(
        max(abs(_angle_delta_deg(row[i], rpy[i])) for i in range(3))
        for row in rpy_rows
    )

    t_b_c = t_base_camera_from_mount(candidate)
    residual_x: list[float] = []
    residual_y: list[float] = []
    residual_yaw: list[float] = []
    for step in accepted_steps:
        for frame in step.get("frames", []) if isinstance(step.get("frames", []), list) else []:
            try:
                x, y, yaw = base_pose_in_dock(
                    t_b_c,
                    _matrix4(frame.get("t_camera_marker"), field="t_camera_marker"),
                    _matrix4(t_marker_dock, field="t_marker_dock"),
                )
                wall = float(frame.get("wall_distance_m"))
            except (TypeError, ValueError, np.linalg.LinAlgError):
                continue
            residual_x.append(float(x - wall))
            residual_y.append(float(y))
            residual_yaw.append(math.degrees(float(yaw)))
    if not residual_x:
        raise ValueError("no residual frames remain for final calibration validation")

    x95 = float(np.percentile(np.abs(np.asarray(residual_x)), 95))
    y95 = float(np.percentile(np.abs(np.asarray(residual_y)), 95))
    yaw95 = float(np.percentile(np.abs(np.asarray(residual_yaw)), 95))
    accepted = bool(
        step_pos_spread <= 0.035
        and step_ang_spread <= 2.0
        and x95 <= 0.025
        and y95 <= 0.020
        and yaw95 <= 1.5
    )
    return {
        "mount": {
            "xyz_m": [round(float(v), 6) for v in xyz],
            "rpy_deg": [round(float(v), 4) for v in rpy],
        },
        "accepted": accepted,
        "step_position_spread_mm": round(step_pos_spread * 1000.0, 2),
        "step_angle_spread_deg": round(step_ang_spread, 3),
        "residual_x_p95_mm": round(x95 * 1000.0, 2),
        "residual_y_p95_mm": round(y95 * 1000.0, 2),
        "residual_yaw_p95_deg": round(yaw95, 3),
        "frame_count": int(len(residual_x)),
    }
