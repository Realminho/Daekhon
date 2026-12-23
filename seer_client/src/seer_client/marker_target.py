"""Per-robot, taught ArUco PnP pose for additional precision docking verification.

This is an optical ArUco PnP camera-frame measurement, not the AMR map pose.
Camera intrinsics/rotation, marker size/ID and calibration must remain the same
between teaching and execution. RealSense depth does not define its target Z.
Y is kept for diagnosis, but a planar AMR cannot control it independently,
so Y is NOT part of the terminal success condition.

The target is an additional fail-closed gate. It never bypasses collision,
LiDAR, emergency-stop or existing controller termination checks.
"""

from __future__ import annotations
from collections import deque

import math
import os
import shutil
import time
from pathlib import Path
from typing import Any, Mapping

from .runtime_mailbox import atomic_write_json, read_json_snapshot

FILENAME = "seer-docking-marker-target.json"
SCHEMA = 2
X_TOLERANCE_M = 0.0015
Z_TOLERANCE_M = 0.001
YAW_TOLERANCE_DEG = 1.0
FINAL_APPROACH_SPEED_MPS = 0.005  # final 1~6mm creep, when X/yaw already aligned
TOLERANCE_FILENAME = "seer-docking-marker-tolerances.json"
TOLERANCE_LIMITS = {"x_tolerance_mm": (0.2, 10.0),
                    "z_tolerance_mm": (0.2, 10.0),
                    "final_approach_speed_mm_s": (0.5, 10.0)}


def tolerance_path(runtime_dir: Path) -> Path:
    return Path(runtime_dir) / TOLERANCE_FILENAME


def _checked_tolerance(key: str, value: Any) -> float:
    try:
        number = float(value)
    except (ValueError, TypeError) as exc:
        raise ValueError(f"{key}: 숫자를 입력해 주세요") from exc
    if key == 'yaw_tolerance_deg':
        if not math.isfinite(number) or number <= 0.:
            raise ValueError('각도 허용오차는 0보다 큰 유한한 숫자로 입력해 주세요')
        return number
    lower, upper = TOLERANCE_LIMITS[key]
    if not math.isfinite(number) or not (lower <= number <= upper):
        raise ValueError(f"{key}: {lower:g} ~ {upper:g} 범위로 입력해 주세요")
    return number


def load_tolerances(runtime_dir: Path, *, robot_ip: str) -> dict[str, float]:
    """AMR별 실행 허용오차. 가르친 PnP 정답 포즈 JSON은 변경하지 않는다."""
    defaults = {"x_tolerance_m": X_TOLERANCE_M,
                "z_tolerance_m": Z_TOLERANCE_M,
                "yaw_tolerance_deg": YAW_TOLERANCE_DEG,
                "final_approach_speed_mps": FINAL_APPROACH_SPEED_MPS}
    path = tolerance_path(runtime_dir)
    if not path.exists():
        return defaults
    obj = read_json_snapshot(path)
    if not isinstance(obj, dict) or obj.get('schema') != 1 or str(obj.get('robot_ip')) != str(robot_ip):
        raise ValueError('marker tolerance settings schema/IP mismatch')
    return {
        "x_tolerance_m": _checked_tolerance('x_tolerance_mm', obj.get('x_tolerance_mm')) / 1000.0,
        "z_tolerance_m": _checked_tolerance('z_tolerance_mm', obj.get('z_tolerance_mm')) / 1000.0,
        "yaw_tolerance_deg": _checked_tolerance('yaw_tolerance_deg', obj.get('yaw_tolerance_deg')),
        "final_approach_speed_mps": _checked_tolerance(
            'final_approach_speed_mm_s', obj.get('final_approach_speed_mm_s', FINAL_APPROACH_SPEED_MPS * 1000.0)) / 1000.0,
    }


def save_tolerances(runtime_dir: Path, *, robot_ip: str, x_tolerance_mm: float,
                    z_tolerance_mm: float, yaw_tolerance_deg: float,
                    final_approach_speed_mm_s: float = 5.0) -> dict[str, float]:
    """Atomically save operator-selected tolerance, effective at next LIVE start."""
    values = {
        'x_tolerance_mm': _checked_tolerance('x_tolerance_mm', x_tolerance_mm),
        'z_tolerance_mm': _checked_tolerance('z_tolerance_mm', z_tolerance_mm),
        'yaw_tolerance_deg': _checked_tolerance('yaw_tolerance_deg', yaw_tolerance_deg),
        'final_approach_speed_mm_s': _checked_tolerance('final_approach_speed_mm_s', final_approach_speed_mm_s),
    }
    atomic_write_json(tolerance_path(runtime_dir), {
        'schema': 1, 'robot_ip': str(robot_ip), 'updated_at': time.time(), **values,
    })
    return {"x_tolerance_m": values["x_tolerance_mm"] / 1000.0,
            "z_tolerance_m": values["z_tolerance_mm"] / 1000.0,
            "yaw_tolerance_deg": values["yaw_tolerance_deg"],
            "final_approach_speed_mps": values["final_approach_speed_mm_s"] / 1000.0}


def effective_final_approach_speed_mps(target: Mapping[str, Any]) -> float:
    """Validated final-Z approach speed from the same per-AMR marker config."""
    configured_mm_s = float(target.get("final_approach_speed_mps", FINAL_APPROACH_SPEED_MPS)) * 1000.0
    return _checked_tolerance("final_approach_speed_mm_s", configured_mm_s) / 1000.0


def effective_tolerances(target: Mapping[str, Any]) -> tuple[float, float, float]:
    """Use validated tolerances for motion and completion."""
    x = _checked_tolerance('x_tolerance_mm', float(target.get('x_tolerance_m', X_TOLERANCE_M)) * 1000) / 1000
    z = _checked_tolerance('z_tolerance_mm', float(target.get('z_tolerance_m', Z_TOLERANCE_M)) * 1000) / 1000
    yaw = _checked_tolerance('yaw_tolerance_deg', target.get('yaw_tolerance_deg', YAW_TOLERANCE_DEG))
    return x, z, yaw


MARKER_TARGET_DIR = "marker-targets"
MODE_FOLDERS = {"marker": "02_marker_fully_inserted",
                "marker_charge_creep": "03_marker_before_pin_insertion",
                "marker_pin_insert": "04_marker_guided_pin_insertion",
                "marker_two_stage": "05_1_marker_before_pin",
                "marker_two_stage_final": "05_2_marker_fully_inserted",
                "marker_reapproach": "06_marker_reapproach_fully_inserted"}


def target_path(runtime_dir: Path, *, dock_mode: str = "marker") -> Path:
    """Independent marker goal per AMR and docking method.

    Preserve legacy mode-2 target by moving a COPY to the new folder on
    first use. Never migrate mode-2 calibration to mode-3. The source file
    stays in place for downgrade/rollback. No silent fallback for mode-3.
    """
    mode = str(dock_mode or "").strip().lower()
    if mode not in MODE_FOLDERS:
        raise ValueError(f"unknown marker target mode: {mode}")
    runtime = Path(runtime_dir)
    dest = runtime / MARKER_TARGET_DIR / MODE_FOLDERS[mode] / FILENAME
    dest.parent.mkdir(parents=True, exist_ok=True)
    if mode == "marker" and not dest.exists():
        legacy = runtime / FILENAME
        if legacy.is_file():
            dest.parent.mkdir(parents=True, exist_ok=True)
            temp = dest.with_name(dest.name + ".legacy-copy.tmp")
            try:
                shutil.copy2(legacy, temp)
                os.replace(temp, dest)
            finally:
                temp.unlink(missing_ok=True)
    return dest


def _finite(data: Mapping[str, Any], field: str) -> float:
    try:
        value = float(data[field])
    except (TypeError, ValueError, KeyError) as exc:
        raise ValueError(f"marker target {field} missing or not numeric") from exc
    if not math.isfinite(value):
        raise ValueError(f"marker target {field} must be finite")
    return value


def wrap_deg(deg: float) -> float:
    return (float(deg) + 180.0) % 360.0 - 180.0


def measurement_from_pnp(detection: Any, *, max_reprojection_error_px: float = 2.0,
                         allow_unreliable_angle: bool = False) -> dict[str, Any] | None:
    """Validated raw ArUco PnP X/Y/Z and horizontal face angle, in camera frame.

    Never substitute depth, held display estimates, or smoothed GUI offsets.
    Uses the camera matrix/180-degree frame convention already handled by
    SquareMarkerPoseDetector. An ambiguous tag face angle is not accepted as
    one-degree reference evidence.
    """
    if detection is None:
        return None
    angle_reliable = bool(getattr(detection, "angle_reliable", False))
    if not angle_reliable and not allow_unreliable_angle:
        return None
    try:
        import numpy as np
        from seer_docking.vision import marker_horizontal_pitch_deg
        matrix = np.asarray(detection.t_camera_marker, dtype=float)
        reprojection = float(detection.reprojection_error_px)
        if matrix.shape != (4, 4) or not np.all(np.isfinite(matrix)):
            return None
        if not math.isfinite(reprojection) or reprojection > max_reprojection_error_px:
            return None
        x_m, y_m, z_m = (float(v) for v in matrix[:3, 3])
        yaw_deg = float(marker_horizontal_pitch_deg(matrix))
        if not (0.045 <= z_m <= 6.0) or not math.isfinite(yaw_deg):
            return None
        return {"x_m": x_m, "y_m": y_m, "z_m": z_m, "yaw_deg": yaw_deg,
                "angle_reliable": angle_reliable}
    except (AttributeError, TypeError, ValueError, OverflowError):
        return None


def estimate_roi_center_xz(corners_px: Any, camera_matrix: Any,
                           tag_size_m: float) -> dict[str, float] | None:
    """Display-only approximate camera X/Z from four detected marker corners.

    A 2-D ROI is not a calibrated 6-DoF pose. Pinhole scale is biased by
    perspective/tilt and corner noise; never feed this result to a controller,
    saved target, or docking PASS. Yaw cannot be reliably inferred from a
    generic enclosing rectangle, and is deliberately not estimated here.
    """
    try:
        import numpy as np
        corners = np.asarray(corners_px, dtype=float).reshape(4, 2)
        k = np.asarray(camera_matrix, dtype=float).reshape(3, 3)
        size = float(tag_size_m)
        fx, fy = float(k[0, 0]), float(k[1, 1])
        cx, cy = float(k[0, 2]), float(k[1, 2])
        if (not np.all(np.isfinite(corners)) or not np.all(np.isfinite(k))
                or not math.isfinite(size) or not 0.005 <= size <= 1.0
                or fx <= 0.0 or fy <= 0.0):
            return None
        edges = np.linalg.norm(np.roll(corners, -1, axis=0) - corners, axis=1)
        if np.min(edges) < 8.0:
            return None
        # Geometric mean of opposite pair lengths, normalized for fx/fy.
        # The result is a rough *range*, especially if tag is oblique.
        width = (float(edges[0]) + float(edges[2])) * 0.5
        height = (float(edges[1]) + float(edges[3])) * 0.5
        pixel_scale = math.sqrt((width / fx) * (height / fy))
        if pixel_scale <= 1e-8:
            return None
        z_m = size / pixel_scale
        if not 0.045 <= z_m <= 6.0:
            return None
        uv = np.mean(corners, axis=0)
        return {"x_m": float((uv[0] - cx) * z_m / fx),
                "y_m": float((uv[1] - cy) * z_m / fy),
                "z_m": float(z_m)}
    except (TypeError, ValueError, OverflowError, ZeroDivisionError):
        return None


class MarkerDisplayHold:
    """Remember only the last validated optical pose for *display*.

    A held measurement is never a motion input, a success/teach sample or a
    live PnP frame. Staleness is exposed explicitly; no artificial value is
    invented before the first accepted observation.
    """

    def __init__(self):
        self._last: dict[str, Any] | None = None
        self._last_at: float | None = None

    def observe(self, timestamp: float, fresh: Mapping[str, Any] | None
                ) -> tuple[dict[str, Any] | None, bool, float | None]:
        if fresh is not None:
            try:
                pose = {k: float(fresh[k]) for k in ("x_m", "y_m", "z_m", "yaw_deg")}
                if not math.isfinite(float(timestamp)) or not all(map(math.isfinite, pose.values())):
                    raise ValueError('nonfinite pose')
            except (KeyError, TypeError, ValueError, OverflowError):
                fresh = None
            else:
                pose["angle_reliable"] = bool(fresh.get("angle_reliable", False))
                self._last = pose
                self._last_at = float(timestamp)
                return dict(self._last), False, 0.0
        if self._last is None or self._last_at is None:
            return None, False, None
        return dict(self._last), True, 1000.0 * max(0.0, float(timestamp) - self._last_at)


class PnpCreepStabilizer:
    """Short rolling median for *steering only*. Never supplies docking completion evidence.

    Reject a sudden outlier and stop rather than silently holding an old pose.
    Lost observations clear history. Completion uses strict raw frames and their
    independent stationary measurement window, never this rolling median.
    """

    def __init__(self, window: int = 5, min_frames: int = 4, max_age_s: float = 0.30,
                 *, preserve_short_dropouts: bool = False, max_sample_gap_s: float = 0.45):
        self.history = deque(maxlen=window)
        self.min_frames = min_frames
        self.max_age_s = max_age_s
        self.reason = "ACQUIRING"
        self.spread_x_mm = None
        self.spread_z_mm = None
        self.spread_yaw_deg = None
        self._coarse = None
        self.preserve_short_dropouts = bool(preserve_short_dropouts)
        self.max_sample_gap_s = float(max_sample_gap_s)

    def update(self, timestamp: float, measurement: Mapping[str, Any] | None) -> dict[str, Any] | None:
        if measurement is None:
            # Mode 3 may keep a SHORT, previously verified median window for
            # quick re-acquisition. Critically, this never returns a steering
            # sample on an invalid frame: the chassis still stops immediately.
            if self.preserve_short_dropouts and self.history:
                while self.history and timestamp - self.history[0][0] > self.max_age_s:
                    self.history.popleft()
                if self.history and timestamp - self.history[-1][0] <= self.max_sample_gap_s:
                    self.reason = "PNP_MISSING_WAIT_FRESH"
                    return None
            self.history.clear()
            self.reason = "MARKER_LOST"
            return None
        try:
            import numpy as np
            coords = [float(measurement[key]) for key in ("x_m", "y_m", "z_m", "yaw_deg")]
            if not all(math.isfinite(v) for v in coords):
                raise ValueError("nonfinite")
        except (ValueError, KeyError, TypeError):
            self.history.clear()
            self.reason = "INVALID_PNP"
            return None
        # Long-range visual approach can estimate X/Z before the small square
        # provides a sufficiently precise face angle. Never mix that coarse
        # phase with strict near-dock samples in one median window.
        # Distance-dependent control quality, with 520/580 mm hysteresis so
        # single-frame range jitter cannot oscillate between approach modes.
        # A doubtful angle is always coarse, including when the tag is close.
        raw_angle_reliable = bool(measurement.get("angle_reliable", True))
        if not raw_angle_reliable:
            coarse = True
        elif self._coarse is None:
            coarse = coords[2] > 0.540
        elif self._coarse:
            coarse = coords[2] > 0.520
        else:
            coarse = coords[2] > 0.580
        if self._coarse is not None and self._coarse != coarse:
            self.history.clear()
        self._coarse = coarse
        # Do not blend pre-gap geometry with the first frame after a real loss.
        if self.history and timestamp - self.history[-1][0] > self.max_sample_gap_s and self.preserve_short_dropouts:
            self.history.clear()
        while self.history and timestamp - self.history[0][0] > self.max_age_s:
            self.history.popleft()
        if self.history:
            hist = np.asarray([h[1] for h in self.history], dtype=float)
            mid = np.median(hist, axis=0)
            yaw_gap = wrap_deg(coords[3] - mid[3])
            # An abrupt 6-mm / 2-degree pose jump is not motor guidance.
            # Clear instead of using stale history. Re-acquire at zero velocity.
            # A distant 40-mm marker covers few pixels; a larger X/Z jitter
            # bound is reasonable for *coarse movement only*, never success.
            x_jump = max(0.006, min(0.020, 0.015 * coords[2])) if coarse else 0.006
            z_jump = max(0.006, min(0.040, 0.030 * coords[2])) if coarse else 0.006
            if (abs(coords[0]-mid[0]) > x_jump or abs(coords[2]-mid[2]) > z_jump
                    or (not coarse and abs(yaw_gap) > 2.0)):
                if not self.preserve_short_dropouts:
                    self.history.clear()
                # A rejected spike is not a new sample. Keep the previous
                # inliers ONLY to recover if fresh inliers reappear promptly.
                self.reason = "PNP_SPIKE_REACQUIRE"
                return None
        self.history.append((timestamp, coords))
        if len(self.history) < self.min_frames:
            self.reason = "ACQUIRING"
            return None
        values = np.asarray([h[1] for h in self.history], dtype=float)
        yaw_ref = values[-1,3]
        unwrapped_yaws = np.asarray([yaw_ref+wrap_deg(y-yaw_ref) for y in values[:,3]])
        self.spread_x_mm = float(np.ptp(values[:,0])*1000)
        self.spread_z_mm = float(np.ptp(values[:,2])*1000)
        self.spread_yaw_deg = float(np.ptp(unwrapped_yaws))
        # Large within-window disagreement means the steering measurement is
        # still uncertain: stop rather than issue a command based on false precision.
        x_spread_limit = max(4.0, min(20.0, float(coords[2]) * 15.0)) if coarse else 4.0
        z_spread_limit = max(4.0, min(40.0, float(coords[2]) * 30.0)) if coarse else 4.0
        if (self.spread_x_mm > x_spread_limit or self.spread_z_mm > z_spread_limit
                or (not coarse and self.spread_yaw_deg > 1.5)):
            self.reason = "PNP_UNSTABLE"
            return None
        med = np.median(values, axis=0)
        # An angle flagged unreliable by the detector is *provisional*. Use
        # small-gain steering only if it is temporally consistent; regardless,
        # never allow this pose to satisfy the 1-degree dock-completion gate.
        yaw_usable = bool(self.spread_yaw_deg <= (3.0 if coarse else 1.5))
        self.reason = ("PNP_COARSE_XZYAW_READY" if coarse and yaw_usable else
                       "PNP_COARSE_XZ_YAW_UNSTABLE" if coarse else "PNP_MEDIAN_READY")
        return {"x_m": float(med[0]), "y_m": float(med[1]),
                "z_m": float(med[2]), "yaw_deg": wrap_deg(float(np.median(unwrapped_yaws))),
                "recent_x_m": tuple(float(value) for value in values[:, 0]),
                "recent_yaw_deg": tuple(float(value) for value in values[:, 3]),
                "angle_reliable": raw_angle_reliable,
                "yaw_usable": yaw_usable,
                "control_stage": "APPROACH_XZ_YAW" if coarse else "PRECISION_XZ_YAW",
                "yaw_provisional": bool(coarse)}


def check_target(data: Mapping[str, Any], *, robot_ip: str, tag_id: int) -> dict[str, Any]:
    """Strict load and identity match; no automatic cross-IP fallback."""
    if int(data.get("schema", -1)) != SCHEMA:
        raise ValueError("marker target schema mismatch")
    if str(data.get("robot_ip", "")) != str(robot_ip):
        raise ValueError("marker target robot_ip does not match this AMR")
    if int(data.get("tag_id", -1)) != int(tag_id):
        raise ValueError("marker target tag_id does not match configured marker")
    if str(data.get("source", "")) != "ARUCO_PNP":
        raise ValueError("marker target requires ARUCO_PNP; re-teach the target after upgrading")
    result = dict(data)
    # Completion tolerances are controller-version policy. Older taught JSON
    # can contain 1mm metadata; update the loaded view without moving the pose.
    result["x_tolerance_m"] = X_TOLERANCE_M
    result["z_tolerance_m"] = Z_TOLERANCE_M
    result["yaw_tolerance_deg"] = YAW_TOLERANCE_DEG
    for field in ("x_m", "y_m", "z_m", "yaw_deg"):
        result[field] = _finite(data, field)
    # Marker-only teaching does not depend on LiDAR wall localization.
    wall = data.get("base_wall_distance_m")
    result["base_wall_distance_m"] = None if wall is None else _finite(data, "base_wall_distance_m")
    # Saved pixel outline is a *visual teaching reference*, not a 3-D pose
    # estimator or a substitute for camera-frame PnP metric control.
    if "corners_px" in result:
        corners = result["corners_px"]
        if (not isinstance(corners, list) or len(corners) != 4
                or any(not isinstance(p, list) or len(p) != 2 for p in corners)):
            raise ValueError("marker target corners_px must contain four pixel pairs")
        result["corners_px"] = [[_finite({"v": n}, "v") for n in p] for p in corners]
        result["frame_width_px"] = int(result.get("frame_width_px", 0))
        result["frame_height_px"] = int(result.get("frame_height_px", 0))
        if result["frame_width_px"] < 1 or result["frame_height_px"] < 1:
            raise ValueError("marker target teaching image size required for corners_px")
    if not (0.045 <= result["z_m"] <= 6.0):
        raise ValueError("marker target PnP Z outside 45mm..6m validity range")
    if result["base_wall_distance_m"] is not None and not (0.20 <= result["base_wall_distance_m"] <= 6.0):
        raise ValueError("marker target wall distance out of permitted range")
    return result


def load_target(path: Path, *, robot_ip: str, tag_id: int) -> dict[str, Any] | None:
    if not Path(path).exists():
        return None
    obj = read_json_snapshot(Path(path))
    if not isinstance(obj, dict):
        raise ValueError("marker target JSON must be an object")
    result = check_target(obj, robot_ip=robot_ip, tag_id=tag_id)
    goal_parent = Path(path).parent
    runtime_root = goal_parent.parents[1] if goal_parent.name in MODE_FOLDERS.values() else goal_parent
    result.update(load_tolerances(runtime_root, robot_ip=robot_ip))
    return result


def save_from_capture(
    path: Path, capture: Mapping[str, Any], *, robot_ip: str, tag_id: int,
    marker_dictionary: str, camera_serial: str = "", camera_mount: Mapping[str, Any] | None = None,
    camera_rotation_deg: int = 0, tag_size_m: float = 0.04,
) -> dict[str, Any]:
    if not capture.get("stable") or int(capture.get("samples", 0)) < 15:
        raise ValueError("capture requires at least 15 stable ArUco PnP frames")
    if (_finite(capture, "spread_x_mm") > 2.0
            or _finite(capture, "spread_z_mm") > 2.0
            or _finite(capture, "spread_yaw_deg") > 0.50):
        raise ValueError("camera pose variation is too large for target teaching")
    result = {
        "schema": SCHEMA,
        "robot_ip": str(robot_ip),
        "tag_id": int(tag_id),
        "marker_dictionary": str(marker_dictionary),
        "camera_serial": str(camera_serial),
        "camera_rotation_deg": int(camera_rotation_deg),
        "tag_size_m": float(tag_size_m),
        "camera_mount": dict(camera_mount or {}),
        "source": "ARUCO_PNP",
        "saved_at": time.time(),
        "x_m": _finite(capture, "x_m"),
        "y_m": _finite(capture, "y_m"),  # diagnostic; no Y motion on a planar AMR
        "z_m": _finite(capture, "z_m"),
        "yaw_deg": _finite(capture, "yaw_deg"),
        # Never copy LiDAR/depth wall distance into the PnP controller target.
        "base_wall_distance_m": None,
        "samples": int(capture["samples"]),
        "spread_x_mm": _finite(capture, "spread_x_mm"),
        "spread_z_mm": _finite(capture, "spread_z_mm"),
        "spread_yaw_deg": _finite(capture, "spread_yaw_deg"),
        "x_tolerance_m": X_TOLERANCE_M,
        "z_tolerance_m": Z_TOLERANCE_M,
        "yaw_tolerance_deg": YAW_TOLERANCE_DEG,
    }
    if capture.get("corners_px") is not None:
        result["corners_px"] = capture["corners_px"]
        result["frame_width_px"] = int(capture["frame_width_px"])
        result["frame_height_px"] = int(capture["frame_height_px"])
    from seer_docking.vision import MARKER_BORDER_POSE_MODEL
    if capture.get("camera_pose_model") == MARKER_BORDER_POSE_MODEL:
        result["camera_pose_model"] = MARKER_BORDER_POSE_MODEL
    if capture.get("source", "ARUCO_PNP") != "ARUCO_PNP":
        raise ValueError("target capture must be ARUCO_PNP")
    check_target(result, robot_ip=robot_ip, tag_id=tag_id)
    atomic_write_json(path, result)
    return result


def evaluate(
    target: Mapping[str, Any] | None,
    *, x_m: float | None, z_m: float | None, yaw_deg: float | None,
    tag_valid: bool, source: str, angle_reliable: bool = True,
) -> dict[str, Any]:
    """Fail closed if the current frame is held, absent, or from another estimator."""
    if target is None:
        return {"enabled": False, "ok": None, "reason": "no taught marker target"}
    result: dict[str, Any] = {"enabled": True, "ok": False, "reason": "invalid measurement"}
    if not tag_valid or source != "ARUCO_PNP":
        return result
    if any(v is None or not math.isfinite(float(v)) for v in (x_m, z_m, yaw_deg)):
        return result
    dx = float(x_m) - float(target["x_m"])
    dz = float(z_m) - float(target["z_m"])
    dyaw = wrap_deg(float(yaw_deg) - float(target["yaw_deg"]))
    x_tol, z_tol, yaw_tol = effective_tolerances(target)
    passed = (bool(angle_reliable) and abs(dx) <= x_tol + 1e-12 and abs(dz) <= z_tol + 1e-12
              and abs(dyaw) <= yaw_tol + 1e-12)
    return {
        "enabled": True, "ok": passed, "reason": ("within tolerance" if passed else
                    "COARSE_ANGLE_UNRELIABLE" if not angle_reliable else "X/Z/yaw mismatch"),
        "dx_mm": round(dx * 1000.0, 3),
        "dz_mm": round(dz * 1000.0, 3),
        "dyaw_deg": round(dyaw, 4),
        "x_tolerance_mm": round(x_tol * 1000, 3),
        "z_tolerance_mm": round(z_tol * 1000, 3),
        "yaw_tolerance_deg": yaw_tol,
    }
