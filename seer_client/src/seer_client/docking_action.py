"""Camera-based AprilTag docking action executed through the existing SeerClient.

The camera loop owns no SEER TCP sockets.  All motion goes through the Adapter's
already-connected :class:`seer_client.client.SeerClient`, so STATE/CONTROL port
serialization, sequence validation, reconnect accounting and the API-2010
watchdog remain in one transport layer.
"""

from __future__ import annotations

import asyncio
from collections import deque
import csv
from dataclasses import dataclass
from datetime import datetime
import json
import math
import os
from pathlib import Path
import queue
import tempfile
import threading
import time
import uuid
from typing import Any, Mapping, Optional

import numpy as np

from seer_docking import (
    CameraVisualServoController,
    DockParams,
    DockPhase,
    DockState,
    PlanarDockEKF,
    VelocityCommand,
    VisualDockObservation,
    differential_wheel_values,
    visual_target_for_base_distance,
)
from seer_docking.camera_source import (
    create_camera_source,
    depth_clearance_in_roi,
    depth_colormap,
    median_depth_at_pixel,
    probe_realsense_camera,
    probe_realsense_camera_quick,
)
from seer_docking.fov_guard import FovGuardParams, TagFovGuard, image_margin_px
from seer_docking.geometry import (
    base_pose_in_dock,
    base_pose_from_marker_center_axis,
    camera_mount_transform,
    wrap_angle,
)
from seer_docking.safety import SafetyGate
from seer_docking.seer_protocol import LiveVelocitySmoother
from seer_docking.vision import MARKER_BORDER_POSE_MODEL, MARKER_BORDER_TARGET_MODES, SquareMarkerPoseDetector, TagDetection
from seer_docking.rgbd_pose import RgbdWallPose, estimate_rgbd_wall_pose
from seer_docking.lidar_pose import LidarTagPose, estimate_lidar_tag_pose
from seer_docking.localization_fusion import SeerTagRelativeFusion
from seer_docking.imu_fusion import ImuMapYawFusion, ImuAttitude, parse_seer_imu_attitude

from .runtime_mailbox import atomic_write_bytes, atomic_write_json, read_json_locked, remove_file_locked
from .camera_cleanup import camera_thread_call, complete_camera_cleanup
from .camera_sessions import begin_camera_session, end_camera_session
from .charge_log_view import KST
from .docking_profiles import docking_profile_path, load_effective_docking_config
from .final_marker_pose import (
    CAPTURE_S, FINAL_VERIFY_TIMEOUT_S, MIN_SPAN_S, MarkerPoseWindow, collect_at_alignment_stop,
    frame_errors, nearly_stopped, write_report,
)
from .marker_creep import (propose as propose_marker_creep, SteeringTrendVerifier,
                           NearDockYawHysteresis, NearDockConflictGuard,
                           Mode3NearApproachSpeedGuard, uses_tight_heading)
from .motor_recovery import motor_motion_action
from .marker_target import MarkerDisplayHold, estimate_roi_center_xz, evaluate as evaluate_marker_target, load_target as load_marker_target, target_path as marker_target_path, wrap_deg as marker_wrap_deg, measurement_from_pnp, PnpCreepStabilizer
from .protocol import ApiNumber, ApiPort




class CameraBusyError(RuntimeError):
    """The physical RealSense is already owned by another Adapter action."""


class CameraOpenError(RuntimeError):
    """RealSense preflight/open failed before the first camera frame."""


def _final_stationary_window_metrics(
    history: deque[tuple[float, float, float, float, float]],
    *,
    min_span_s: float,
    pose_span_m: float,
    yaw_span_rad: float,
    wall_span_m: float,
) -> tuple[bool, float, float, float]:
    """Return physical-stationarity evidence for FINAL_HOLD.

    Each sample is ``(monotonic_s, map_x_m, map_y_m, map_yaw_rad, wall_m)``.
    Raw SEER velocity is deliberately excluded because some physical AMRs
    report non-zero velocity spikes while map pose and LiDAR wall distance are
    stationary.
    """

    if len(history) < 5:
        return False, float("inf"), float("inf"), float("inf")
    if history[-1][0] - history[0][0] < float(min_span_s):
        return False, float("inf"), float("inf"), float("inf")

    xs = [row[1] for row in history]
    ys = [row[2] for row in history]
    yaws = [row[3] for row in history]
    walls = [row[4] for row in history]
    position_span = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
    yaw_ref = yaws[0]
    yaw_offsets = [wrap_angle(yaw - yaw_ref) for yaw in yaws]
    yaw_span = max(yaw_offsets) - min(yaw_offsets)
    wall_span = max(walls) - min(walls)
    stable = bool(
        position_span <= float(pose_span_m)
        and yaw_span <= float(yaw_span_rad)
        and wall_span <= float(wall_span_m)
    )
    return stable, position_span, yaw_span, wall_span


@dataclass(slots=True)
class LidarChassisClearance:
    """Robot-local obstacle clearance around the rectangular chassis.

    API-1009 points are normalized to world XY by ``_extract_laser_points``.
    This snapshot converts them back to the current base frame so narrow-passage
    decisions and recording overlays use the same physical chassis geometry.
    """

    front_left_m: float = math.inf
    front_right_m: float = math.inf
    rear_left_m: float = math.inf
    rear_right_m: float = math.inf
    forward_m: float = math.inf
    nearest_m: float = math.inf
    nearest_zone: str = ""
    nearest_x_m: float | None = None
    nearest_y_m: float | None = None
    front_left_x_m: float | None = None
    front_left_y_m: float | None = None
    front_right_x_m: float | None = None
    front_right_y_m: float | None = None
    rear_left_x_m: float | None = None
    rear_left_y_m: float | None = None
    rear_right_x_m: float | None = None
    rear_right_y_m: float | None = None


def _lidar_chassis_clearance(
    points_world: list[list[float]],
    robot_map_pose: tuple[float, float, float] | None,
    *,
    chassis_head_m: float,
    chassis_tail_m: float,
    chassis_width_m: float,
    forward_side_margin_m: float = 0.08,
) -> LidarChassisClearance:
    """Return per-corner and forward clearances in the AMR base frame.

    A point is measured to the physical rectangle, not merely to the LiDAR
    origin.  Points that fall inside the chassis rectangle are ignored as
    self-reflections.  Quadrants provide the corner/sweep labels used by the
    turn-escape logic and by the recorded Top-view BLOCK marker.
    """

    out = LidarChassisClearance()
    if robot_map_pose is None or not points_world:
        return out
    rx, ry, yaw = map(float, robot_map_pose)
    c, ss = math.cos(yaw), math.sin(yaw)
    head = max(0.05, float(chassis_head_m))
    tail = max(0.05, float(chassis_tail_m))
    half_w = max(0.05, 0.5 * float(chassis_width_m))
    forward_pad = max(0.0, float(forward_side_margin_m))
    mins = {
        "LEFT_FRONT": math.inf,
        "RIGHT_FRONT": math.inf,
        "LEFT_REAR": math.inf,
        "RIGHT_REAR": math.inf,
    }
    nearest_by_zone: dict[str, tuple[float, float, float]] = {}

    for raw in points_world:
        if not isinstance(raw, (list, tuple)) or len(raw) < 2:
            continue
        try:
            wx, wy = float(raw[0]), float(raw[1])
        except (TypeError, ValueError):
            continue
        if not (math.isfinite(wx) and math.isfinite(wy)):
            continue
        dxw, dyw = wx - rx, wy - ry
        x = c * dxw + ss * dyw
        y = -ss * dxw + c * dyw

        # Ignore robot-body/self returns. Keep points immediately outside the
        # rectangle because those are exactly the narrow-corridor hazards.
        if -tail <= x <= head and -half_w <= y <= half_w:
            continue

        if x >= 0.0:
            zone = "LEFT_FRONT" if y >= 0.0 else "RIGHT_FRONT"
            dx_rect = max(0.0, x - head)
        else:
            zone = "LEFT_REAR" if y >= 0.0 else "RIGHT_REAR"
            dx_rect = max(0.0, -tail - x)
        dy_rect = max(0.0, abs(y) - half_w)
        clearance = math.hypot(dx_rect, dy_rect)
        if clearance < mins[zone]:
            mins[zone] = clearance
            nearest_by_zone[zone] = (clearance, x, y)
        if clearance < out.nearest_m:
            out.nearest_m = clearance
            out.nearest_zone = zone
            out.nearest_x_m = x
            out.nearest_y_m = y

        if x >= head and abs(y) <= half_w + forward_pad:
            out.forward_m = min(out.forward_m, max(0.0, x - head))

    out.front_left_m = mins["LEFT_FRONT"]
    out.front_right_m = mins["RIGHT_FRONT"]
    out.rear_left_m = mins["LEFT_REAR"]
    out.rear_right_m = mins["RIGHT_REAR"]
    for zone, attrs in {
        "LEFT_FRONT": ("front_left_x_m", "front_left_y_m"),
        "RIGHT_FRONT": ("front_right_x_m", "front_right_y_m"),
        "LEFT_REAR": ("rear_left_x_m", "rear_left_y_m"),
        "RIGHT_REAR": ("rear_right_x_m", "rear_right_y_m"),
    }.items():
        if zone in nearest_by_zone:
            _clearance, px, py = nearest_by_zone[zone]
            setattr(out, attrs[0], px)
            setattr(out, attrs[1], py)
    return out


def _turn_sweep_obstacle(
    clearance: LidarChassisClearance,
    omega: float,
) -> tuple[float, str, float | None, float | None]:
    """Return the leading corner obstacle for an in-place yaw request.

    Right/clockwise yaw sweeps LEFT_FRONT and RIGHT_REAR first; left/CCW yaw
    sweeps RIGHT_FRONT and LEFT_REAR.  This mirrors the corner motion of a
    rectangular vehicle around its actual rotation centre.
    """

    if float(omega) < 0.0:
        candidates = [
            (clearance.front_left_m, "LEFT_FRONT"),
            (clearance.rear_right_m, "RIGHT_REAR"),
        ]
    else:
        candidates = [
            (clearance.front_right_m, "RIGHT_FRONT"),
            (clearance.rear_left_m, "LEFT_REAR"),
        ]
    value, zone = min(candidates, key=lambda item: item[0])
    coords = {
        "LEFT_FRONT": (clearance.front_left_x_m, clearance.front_left_y_m),
        "RIGHT_FRONT": (clearance.front_right_x_m, clearance.front_right_y_m),
        "LEFT_REAR": (clearance.rear_left_x_m, clearance.rear_left_y_m),
        "RIGHT_REAR": (clearance.rear_right_x_m, clearance.rear_right_y_m),
    }
    px, py = coords[zone]
    return value, zone, px, py


def _manual_yaw_only_command(
    yaw_error_rad: float,
    *,
    speed_rps: float,
    tolerance_rad: float,
) -> tuple[VelocityCommand, bool]:
    """One-shot yaw stage command.  Translation is always disabled."""

    error = wrap_angle(float(yaw_error_rad))
    if abs(error) <= max(0.0, float(tolerance_rad)):
        return VelocityCommand(0.0, 0.0), True
    return VelocityCommand(0.0, -math.copysign(abs(float(speed_rps)), error)), False


def _manual_straight_heading_hold(
    anchor_pose: tuple[float, float, float],
    current_pose: tuple[float, float, float],
    *,
    speed_mps: float,
    kp: float,
    deadband_rad: float,
    limit_rps: float,
) -> tuple[VelocityCommand, float, float]:
    """Hold the start heading using SEER/IMU only and report cross-track drift."""

    ax, ay, target_yaw = [float(v) for v in anchor_pose]
    cx, cy, current_yaw = [float(v) for v in current_pose]
    heading_error = wrap_angle(target_yaw - current_yaw)
    dx = cx - ax
    dy = cy - ay
    cross_track = -math.sin(target_yaw) * dx + math.cos(target_yaw) * dy
    if abs(heading_error) <= max(0.0, float(deadband_rad)):
        omega = 0.0
    else:
        omega = float(np.clip(float(kp) * heading_error, -abs(float(limit_rps)), abs(float(limit_rps))))
    return VelocityCommand(float(speed_mps), omega), heading_error, cross_track


def _stable_world_axis_anchor(
    samples: deque[tuple[float, float, float]],
    *,
    required_samples: int,
    max_position_spread_m: float,
    max_yaw_spread_rad: float,
) -> tuple[float, float, float] | None:
    """Median a short series of map->dock anchors and reject an unstable lock."""

    stats = _world_axis_anchor_window(samples, required_samples=required_samples)
    if stats is None:
        return None
    (mx, my, myaw), pos_spread, yaw_spread, _position_inliers, _yaw_inliers = stats
    if pos_spread > float(max_position_spread_m) or yaw_spread > float(max_yaw_spread_rad):
        return None
    return mx, my, myaw


def _world_axis_anchor_window(
    samples: deque[tuple[float, float, float]],
    *,
    required_samples: int,
    position_inlier_m: float | None = None,
    yaw_inlier_rad: float | None = None,
) -> tuple[tuple[float, float, float], float, float, int, int] | None:
    """Return the N-sample median plus robust spread diagnostics.

    The near-field refresh is explicitly a five-fresh-sample median.  A single
    LiDAR wall fit outlier should not invalidate an otherwise good median, so
    callers can also inspect how many samples lie inside their configured
    position/yaw bands instead of relying only on the worst sample.
    """

    required = int(required_samples)
    if len(samples) < required:
        return None
    recent = list(samples)[-required:]
    xs = np.asarray([v[0] for v in recent], dtype=float)
    ys = np.asarray([v[1] for v in recent], dtype=float)
    yaw_ref = float(recent[-1][2])
    yaws = np.asarray(
        [yaw_ref + wrap_angle(float(v[2]) - yaw_ref) for v in recent],
        dtype=float,
    )
    mx = float(np.median(xs))
    my = float(np.median(ys))
    myaw = wrap_angle(float(np.median(yaws)))
    position_errors = [
        math.hypot(float(x) - mx, float(y) - my) for x, y, _ in recent
    ]
    yaw_errors = [
        abs(wrap_angle(float(yaw) - myaw)) for _, _, yaw in recent
    ]
    pos_spread = max(position_errors)
    yaw_spread = max(yaw_errors)
    position_inliers = required if position_inlier_m is None else sum(
        error <= float(position_inlier_m) for error in position_errors
    )
    yaw_inliers = required if yaw_inlier_rad is None else sum(
        error <= float(yaw_inlier_rad) for error in yaw_errors
    )
    return (mx, my, myaw), pos_spread, yaw_spread, int(position_inliers), int(yaw_inliers)


def _world_axis_joint_consensus_window(
    samples: deque[tuple[float, float, float]],
    *,
    required_samples: int,
    position_inlier_m: float,
    yaw_inlier_rad: float,
) -> tuple[tuple[float, float, float], float, float, int, int, int, float, float] | None:
    """Robustly refine a map->dock anchor from one fresh sample window.

    A wall/RGB sample can occasionally jump while the chassis is completely
    still.  The old near-field gate counted position and yaw inliers separately
    around the all-sample median, so two isolated outliers could make a good
    5/7 majority fail forever.  This helper finds the *joint* position+yaw
    consensus, re-medians only that cluster, and reports both consensus spread
    and raw all-sample spread for diagnostics.
    """

    required = int(required_samples)
    if len(samples) < required:
        return None
    recent = list(samples)[-required:]

    def _median_anchor(items: list[tuple[float, float, float]]) -> tuple[float, float, float]:
        xs = np.asarray([v[0] for v in items], dtype=float)
        ys = np.asarray([v[1] for v in items], dtype=float)
        yaw_ref = float(items[-1][2])
        yaws = np.asarray(
            [yaw_ref + wrap_angle(float(v[2]) - yaw_ref) for v in items],
            dtype=float,
        )
        return float(np.median(xs)), float(np.median(ys)), wrap_angle(float(np.median(yaws)))

    def _errors(anchor: tuple[float, float, float]):
        ax, ay, ayaw = anchor
        pos = np.asarray(
            [math.hypot(float(x) - ax, float(y) - ay) for x, y, _ in recent],
            dtype=float,
        )
        yaw = np.asarray(
            [abs(wrap_angle(float(th) - ayaw)) for _, _, th in recent],
            dtype=float,
        )
        return pos, yaw

    initial = _median_anchor(recent)
    raw_pos, raw_yaw = _errors(initial)
    raw_pos_spread = float(np.max(raw_pos))
    raw_yaw_spread = float(np.max(raw_yaw))

    joint = (raw_pos <= float(position_inlier_m)) & (raw_yaw <= float(yaw_inlier_rad))
    if int(np.count_nonzero(joint)) >= 3:
        cluster = [sample for sample, keep in zip(recent, joint.tolist()) if keep]
        refined = _median_anchor(cluster)
        pos_err, yaw_err = _errors(refined)
        joint = (pos_err <= float(position_inlier_m)) & (yaw_err <= float(yaw_inlier_rad))
        if int(np.count_nonzero(joint)) >= 3:
            cluster = [sample for sample, keep in zip(recent, joint.tolist()) if keep]
            refined = _median_anchor(cluster)
            pos_err, yaw_err = _errors(refined)
            joint = (pos_err <= float(position_inlier_m)) & (yaw_err <= float(yaw_inlier_rad))
        anchor = refined
    else:
        anchor = initial
        pos_err, yaw_err = raw_pos, raw_yaw

    position_inliers = int(np.count_nonzero(pos_err <= float(position_inlier_m)))
    yaw_inliers = int(np.count_nonzero(yaw_err <= float(yaw_inlier_rad)))
    joint_inliers = int(np.count_nonzero(joint))
    if joint_inliers:
        consensus_pos_spread = float(np.max(pos_err[joint]))
        consensus_yaw_spread = float(np.max(yaw_err[joint]))
    else:
        consensus_pos_spread = float(np.max(pos_err))
        consensus_yaw_spread = float(np.max(yaw_err))

    return (
        anchor,
        consensus_pos_spread,
        consensus_yaw_spread,
        position_inliers,
        yaw_inliers,
        joint_inliers,
        raw_pos_spread,
        raw_yaw_spread,
    )


def _world_axis_lock_path(status_path: Path) -> Path:
    return Path(status_path).parent / "seer-docking-world-axis-lock.json"


def _save_world_axis_lock(
    path: Path,
    *,
    anchor_pose: tuple[float, float, float],
    robot_ip: str,
    source: str,
    sample_count: int,
) -> None:
    atomic_write_json(
        path,
        {
            "schema": 1,
            "saved_at": time.time(),
            "robot_ip": str(robot_ip or ""),
            "source": str(source or "-"),
            "sample_count": int(sample_count),
            "map_to_dock": [float(anchor_pose[0]), float(anchor_pose[1]), float(anchor_pose[2])],
        },
    )


def _load_world_axis_lock(
    path: Path,
    *,
    robot_ip: str,
    max_age_s: float,
) -> tuple[tuple[float, float, float], dict[str, Any]] | None:
    try:
        payload = read_json_locked(path, timeout_s=0.35)
    except Exception:
        return None
    if not isinstance(payload, Mapping):
        return None
    values = payload.get("map_to_dock")
    if not isinstance(values, (list, tuple)) or len(values) != 3:
        return None
    saved_robot = str(payload.get("robot_ip", "") or "")
    if saved_robot and str(robot_ip or "") and saved_robot != str(robot_ip or ""):
        return None
    try:
        saved_at = float(payload.get("saved_at", 0.0) or 0.0)
        anchor = tuple(float(v) for v in values)
    except (TypeError, ValueError):
        return None
    if saved_at <= 0.0 or time.time() - saved_at > max(1.0, float(max_age_s)):
        return None
    if not all(math.isfinite(v) for v in anchor):
        return None
    return (anchor[0], anchor[1], wrap_angle(anchor[2])), dict(payload)


class _StableDisplayPoseFilter:
    """Camera-only temporal filter for human-facing marker-axis geometry.

    Planar square PnP orientation is much noisier than translation, even when
    the camera and marker are physically motionless.  The controller already
    has its own EKF, so this filter is deliberately display-only: it keeps the
    WebUI/preview pose quiet without changing the motion controller's source of
    truth.  Real movement is still followed quickly through the fast path.
    """

    def __init__(
        self,
        *,
        median_window: int = 17,
        moving_median_window: int = 3,
        position_deadband_m: float = 0.0008,
        position_slow_alpha: float = 0.08,
        position_moving_alpha: float = 0.28,
        position_fast_alpha: float = 0.50,
        position_fast_threshold_m: float = 0.025,
        yaw_hold_deadband_deg: float = 0.18,
        yaw_slow_alpha: float = 0.05,
        yaw_moving_alpha: float = 0.28,
        yaw_fast_alpha: float = 0.50,
        yaw_fast_threshold_deg: float = 1.20,
    ) -> None:
        window = max(3, int(median_window))
        if window % 2 == 0:
            window += 1
        self._x_samples: deque[float] = deque(maxlen=window)
        self._y_samples: deque[float] = deque(maxlen=window)
        self._yaw_samples: deque[float] = deque(maxlen=window)
        self.moving_median_window = max(1, min(window, int(moving_median_window)))
        self.position_deadband_m = max(0.0, float(position_deadband_m))
        self.position_slow_alpha = float(np.clip(position_slow_alpha, 0.01, 1.0))
        self.position_moving_alpha = float(np.clip(position_moving_alpha, self.position_slow_alpha, 1.0))
        self.position_fast_alpha = float(np.clip(position_fast_alpha, self.position_moving_alpha, 1.0))
        self.position_fast_threshold_m = max(self.position_deadband_m + 1e-6, float(position_fast_threshold_m))
        self.yaw_hold_deadband_deg = max(0.0, float(yaw_hold_deadband_deg))
        self.yaw_slow_alpha = float(np.clip(yaw_slow_alpha, 0.01, 1.0))
        self.yaw_moving_alpha = float(np.clip(yaw_moving_alpha, self.yaw_slow_alpha, 1.0))
        self.yaw_fast_alpha = float(np.clip(yaw_fast_alpha, self.yaw_moving_alpha, 1.0))
        self.yaw_fast_threshold_deg = max(self.yaw_hold_deadband_deg + 1e-6, float(yaw_fast_threshold_deg))
        self.x: float | None = None
        self.y: float | None = None
        self.yaw_deg: float | None = None

    @staticmethod
    def _wrap_deg(value: float) -> float:
        return float((float(value) + 180.0) % 360.0 - 180.0)

    def reset(self) -> None:
        self._x_samples.clear()
        self._y_samples.clear()
        self._yaw_samples.clear()
        self.x = None
        self.y = None
        self.yaw_deg = None

    def update(
        self,
        x_m: float,
        y_m: float,
        yaw_deg: float,
        *,
        moving: bool,
    ) -> tuple[float, float, float]:
        x_m = float(x_m)
        y_m = float(y_m)
        yaw_deg = self._wrap_deg(yaw_deg)
        if self.x is None or self.y is None or self.yaw_deg is None:
            self.x, self.y, self.yaw_deg = x_m, y_m, yaw_deg
            self._x_samples.append(x_m)
            self._y_samples.append(y_m)
            self._yaw_samples.append(yaw_deg)
            return self.x, self.y, self.yaw_deg

        self._x_samples.append(x_m)
        self._y_samples.append(y_m)
        # Unwrap each incoming yaw around the current displayed estimate before
        # taking a temporal median, so +/-180 degree crossings stay continuous.
        yaw_unwrapped = self.yaw_deg + self._wrap_deg(yaw_deg - self.yaw_deg)
        self._yaw_samples.append(yaw_unwrapped)

        # Always reject one-frame spikes before drawing. During motion use a
        # shorter median window so the picture follows the real chassis with
        # only a small visual lag; while stationary use the full window.
        active_n = self.moving_median_window if moving else len(self._x_samples)
        active_n = max(1, min(active_n, len(self._x_samples)))
        tx = float(np.median(np.asarray(list(self._x_samples)[-active_n:], dtype=float)))
        ty = float(np.median(np.asarray(list(self._y_samples)[-active_n:], dtype=float)))
        tyaw = float(np.median(np.asarray(list(self._yaw_samples)[-active_n:], dtype=float)))

        dpos = math.hypot(tx - self.x, ty - self.y)
        if dpos > self.position_deadband_m:
            if dpos >= self.position_fast_threshold_m:
                pa = self.position_fast_alpha
            elif moving:
                pa = self.position_moving_alpha
            else:
                pa = self.position_slow_alpha
            self.x += pa * (tx - self.x)
            self.y += pa * (ty - self.y)

        dyaw = tyaw - self.yaw_deg
        yaw_deadband = min(self.yaw_hold_deadband_deg, 0.05) if moving else self.yaw_hold_deadband_deg
        if abs(dyaw) > yaw_deadband:
            if abs(dyaw) >= self.yaw_fast_threshold_deg:
                ya = self.yaw_fast_alpha
            elif moving:
                ya = self.yaw_moving_alpha
            else:
                ya = self.yaw_slow_alpha
            self.yaw_deg = self._wrap_deg(self.yaw_deg + ya * dyaw)

        return float(self.x), float(self.y), float(self.yaw_deg)


class CameraLease:
    """Cross-process lease for one physical RealSense device.

    The WebUI can launch several SEER Adapter processes for several robot IPs,
    while the PC still has only one RealSense.  Without a process-wide lease a
    PREVIEW action on one Adapter and a LIVE action on another can both call
    ``pipeline.start()``, leaving the second action stuck at CAMERA_OPEN and
    the browser showing the last JPEG from the first run.
    """

    def __init__(self, path: Path, token: str, owner: Mapping[str, Any]) -> None:
        self.path = Path(path)
        self.token = str(token)
        self.owner = dict(owner)
        self.acquired = False

    @staticmethod
    def _pid_alive(pid: int) -> bool:
        if pid <= 0:
            return False
        if pid == os.getpid():
            return True
        if os.name == "nt":
            try:
                import ctypes
                from ctypes import wintypes

                PROCESS_QUERY_LIMITED_INFORMATION = 0x1000
                SYNCHRONIZE = 0x00100000
                WAIT_OBJECT_0 = 0x00000000
                WAIT_TIMEOUT = 0x00000102
                ERROR_INVALID_PARAMETER = 87
                kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
                kernel32.OpenProcess.argtypes = [wintypes.DWORD, wintypes.BOOL, wintypes.DWORD]
                kernel32.OpenProcess.restype = wintypes.HANDLE
                kernel32.WaitForSingleObject.argtypes = [wintypes.HANDLE, wintypes.DWORD]
                kernel32.WaitForSingleObject.restype = wintypes.DWORD
                kernel32.CloseHandle.argtypes = [wintypes.HANDLE]
                kernel32.CloseHandle.restype = wintypes.BOOL
                ctypes.set_last_error(0)
                handle = kernel32.OpenProcess(
                    PROCESS_QUERY_LIMITED_INFORMATION | SYNCHRONIZE, False, int(pid)
                )
                if not handle:
                    # Access denied (including a protected live process) and
                    # inspection failures are not proof that the owner died.
                    return ctypes.get_last_error() != ERROR_INVALID_PARAMETER
                try:
                    result = int(kernel32.WaitForSingleObject(handle, 0))
                    if result == WAIT_OBJECT_0:
                        return False
                    if result == WAIT_TIMEOUT:
                        return True
                    return True
                finally:
                    kernel32.CloseHandle(handle)
            except Exception:
                # If Windows process inspection is unavailable, do not steal a
                # possibly valid camera lease.  A clean owner removes it.
                return True
        try:
            os.kill(int(pid), 0)
            return True
        except ProcessLookupError:
            return False
        except PermissionError:
            return True
        except OSError:
            return True

    @classmethod
    def for_camera(
        cls,
        camera_cfg: Mapping[str, Any],
        *,
        robot_ip: str,
        action_id: str,
        run_mode: str,
    ) -> "CameraLease":
        camera_type = str(camera_cfg.get("type", "realsense") or "realsense").lower()
        serial = str(camera_cfg.get("serial", "") or "").strip()
        key_raw = serial or ("default" if camera_type == "realsense" else camera_type)
        key = "".join(ch if ch.isalnum() or ch in "-_" else "_" for ch in key_raw) or "default"
        root = Path(tempfile.gettempdir()) / "seer-camera-docking"
        path = root / f"camera-{key}.lease.json"
        token = uuid.uuid4().hex
        owner = {
            "schema": 1,
            "token": token,
            "pid": os.getpid(),
            "robot_ip": str(robot_ip or ""),
            "action_id": str(action_id or ""),
            "run_mode": str(run_mode or ""),
            "camera_key": key,
            "created_at": time.time(),
        }
        return cls(path, token, owner)

    @staticmethod
    def _wait_parameters(wait_timeout_s: float, poll_interval_s: float) -> tuple[float, float]:
        timeout_s, poll_s = float(wait_timeout_s), float(poll_interval_s)
        if not math.isfinite(timeout_s) or not math.isfinite(poll_s):
            raise ValueError("camera lease wait parameters must be finite")
        return max(0.0, min(10.0, timeout_s)), max(0.02, min(0.25, poll_s))

    @staticmethod
    def _owner_pid(current: Any) -> int | None:
        # An incomplete/unknown metadata file is not evidence of a dead owner.
        # In particular, never steal a newly created but not yet written file.
        if not isinstance(current, dict) or type(current.get("schema")) is not int or current["schema"] != 1:
            return None
        pid = current.get("pid")
        token = current.get("token")
        created_at = current.get("created_at")
        if type(pid) is not int or not 0 < pid <= 0xFFFFFFFF:
            return None
        if not isinstance(token, str) or not token.strip():
            return None
        if isinstance(created_at, bool) or not isinstance(created_at, (int, float)):
            return None
        try:
            valid_created_at = math.isfinite(created_at) and created_at > 0
        except OverflowError:
            valid_created_at = False
        if not valid_created_at:
            return None
        return pid

    def _acquire_once(self) -> None:
        from .runtime_mailbox import RuntimeMailboxBusy, runtime_file_lock

        self.path.parent.mkdir(parents=True, exist_ok=True)
        raw = json.dumps(self.owner, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
        try:
            # All upgraded Adapters use this OS lock for create, stale recovery
            # and release.  No wait/sleep occurs while metadata is locked.
            with runtime_file_lock(self.path, timeout_s=0.01):
                try:
                    current = json.loads(self.path.read_text(encoding="utf-8"))
                except FileNotFoundError:
                    current = None
                except (OSError, ValueError) as exc:
                    raise CameraBusyError("camera lease metadata is unreadable; owner is protected") from exc
                else:
                    owner_pid = self._owner_pid(current)
                    if owner_pid is None:
                        raise CameraBusyError("camera lease metadata is incomplete or unknown; owner is protected")
                    if self._pid_alive(owner_pid):
                        raise CameraBusyError(
                            "RealSense is already in use: "
                            f"pid={owner_pid} robot={current.get('robot_ip','?')} "
                            f"mode={current.get('run_mode','?')} action={current.get('action_id','?')}"
                        )
                    # The metadata cannot be replaced by another upgraded
                    # Adapter between this dead-PID check and our new owner.
                    self.path.unlink()

                fd = os.open(str(self.path), os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
                try:
                    with os.fdopen(fd, "wb") as stream:
                        stream.write(raw)
                        stream.flush()
                except BaseException:
                    # We alone created this file under the metadata lock.
                    self.path.unlink(missing_ok=True)
                    raise
                self.acquired = True
        except RuntimeMailboxBusy as exc:
            raise CameraBusyError("camera lease metadata is busy") from exc
        except OSError as exc:
            raise CameraBusyError(f"camera lease metadata cannot be updated: {exc}") from exc

    def acquire(self, *, wait_timeout_s: float = 0.0, poll_interval_s: float = 0.05) -> None:
        timeout_s, poll_s = self._wait_parameters(wait_timeout_s, poll_interval_s)
        deadline = time.monotonic() + timeout_s
        while True:
            try:
                self._acquire_once()
                return
            except CameraBusyError:
                remaining_s = deadline - time.monotonic()
                if remaining_s <= 0:
                    raise
            time.sleep(min(poll_s, remaining_s))

    async def acquire_async(self, *, wait_timeout_s: float = 0.0, poll_interval_s: float = 0.05) -> None:
        """Wait cooperatively; cancellation cannot leave a background acquirer."""
        timeout_s, poll_s = self._wait_parameters(wait_timeout_s, poll_interval_s)
        deadline = time.monotonic() + timeout_s
        while True:
            try:
                self.acquire(wait_timeout_s=0.0, poll_interval_s=poll_s)
                # No await between acquiring and handing ownership to caller.
                return
            except CameraBusyError:
                remaining_s = deadline - time.monotonic()
                if remaining_s <= 0:
                    raise
            await asyncio.sleep(min(poll_s, remaining_s))

    def release(self) -> None:
        from .runtime_mailbox import RuntimeMailboxBusy, runtime_file_lock

        if not self.acquired:
            return
        deadline = time.monotonic() + 0.25
        while True:
            try:
                with runtime_file_lock(self.path, timeout_s=0.01):
                    try:
                        current = json.loads(self.path.read_text(encoding="utf-8"))
                    except FileNotFoundError:
                        self.acquired = False
                        return
                    except (OSError, ValueError) as exc:
                        raise CameraBusyError("camera lease metadata cannot be verified for release") from exc
                    if isinstance(current, dict) and current.get("token") == self.token:
                        self.path.unlink(missing_ok=True)
                    self.acquired = False
                    return
            except RuntimeMailboxBusy as exc:
                if time.monotonic() >= deadline:
                    raise CameraBusyError("camera lease metadata is busy during release") from exc
            time.sleep(0.005)


def preview_telemetry_path(preview_path: Path) -> Path:
    """Sidecar written from the exact worker that publishes each JPEG frame."""

    preview_path = Path(preview_path)
    return preview_path.with_name(preview_path.stem + "-telemetry.json")


def _clear_stale_preview(path: Path) -> None:
    """Invalidate both the old JPEG and its frame telemetry.

    Deletion can lose a short race with an already-connected MJPEG reader on
    Windows.  The WebUI therefore also checks the per-run ``session_id`` in the
    telemetry sidecar before it serves a frame.  Even if deletion loses that
    race, an old picture can no longer masquerade as the new camera session.
    """

    for target in (Path(path), preview_telemetry_path(Path(path))):
        try:
            remove_file_locked(target, timeout_s=0.35)
        except (OSError, TimeoutError):
            pass


@dataclass(slots=True)
class DockingRunResult:
    success: bool
    message: str
    phase: str


_RECORD_CSV_FIELDS = (
    "timestamp_iso",
    "timestamp_epoch_s",
    "elapsed_s",
    "status",
    "phase",
    "manual_stage",
    "dock_mode",
    "run_mode",
    "marker_target_enabled",
    "marker_target_x_m",
    "marker_target_z_m",
    "marker_target_yaw_deg",
    "marker_cam_x_m",
    "marker_cam_y_m",
    "marker_cam_z_m",
    "marker_axis_yaw_deg",
    "marker_dx_mm",
    "marker_dz_mm",
    "marker_dyaw_deg",
    "marker_x_tolerance_mm",
    "marker_z_tolerance_mm",
    "marker_yaw_tolerance_deg",
    "marker_target_ok",
    "marker_target_reason",
    "marker_tracking_frame_valid",
    "marker_target_frame_valid",
    "marker_tracking_quality",
    "marker_corner_source",
    "marker_pose_model",
    "marker_display_held",
    "marker_display_age_ms",
    "marker_approach_stage",
    "marker_filter_state",
    "marker_pnp_rejection_reason",
    "marker_proposal_reason",
    "marker_safety_gate_reason",
    "marker_proposed_v_mps",
    "marker_proposed_w_rps",
    "marker_steer_x_component_rps",
    "marker_steer_yaw_component_rps",
    "marker_steer_direction_check",
    "marker_near_steering_priority",
    "marker_near_conflict_guard",
    "marker_near_speed_latched",
    "marker_near_speed_cap_mm_s",
    "marker_near_speed_guard_version",
    "two_stage_phase",
    "two_stage_speed_cap_mm_s",
    "two_stage_feedback_ready",
    "reapproach_phase",
    "reapproach_trigger_dz_mm",
    "reapproach_trigger_latched",
    "marker_steer_x_trend_mm",
    "marker_depth_guard",
    "motion_transmitted",
    "world_axis_locked",
    "world_axis_lock_source",
    "world_axis_lock_samples",
    "world_axis_lock_loaded",
    "tag_visible",
    "tag_control_valid",
    "tag_display_held",
    "axis_distance_m",
    "axis_error_m",
    "yaw_error_deg",
    "pose_measurement_source",
    "display_pose_source",
    "pose_measurement_confidence",
    "wall_plane_rms_mm",
    "wall_plane_inlier_ratio",
    "pose_yaw_sigma_deg",
    "pnp_yaw_error_deg",
    "rgbd_axis_distance_m",
    "lidar_wall_distance_m",
    "lidar_wall_rms_mm",
    "laser_age_ms",
    "laser_point_count",
    "lidar_front_left_clearance_m",
    "lidar_front_right_clearance_m",
    "lidar_rear_left_clearance_m",
    "lidar_rear_right_clearance_m",
    "lidar_forward_clearance_m",
    "blocked_obstacle_zone",
    "blocked_obstacle_x_m",
    "blocked_obstacle_y_m",
    "narrow_escape_active",
    "narrow_escape_zone",
    "narrow_escape_elapsed_s",
    "narrow_escape_distance_m",
    "narrow_escape_clearance_gain_m",
    "narrow_escape_attempt_count",
    "narrow_escape_total_distance_m",
    "imu_age_ms",
    "imu_yaw_deg",
    "imu_yaw_rate_rps",
    "imu_yaw_fusion_source",
    "fusion_map_yaw_deg",
    "seer_map_x_m",
    "seer_map_y_m",
    "seer_map_yaw_deg",
    "seer_localization_score",
    "straight_target_heading_deg",
    "straight_current_heading_deg",
    "straight_heading_error_deg",
    "straight_cross_track_m",
    "straight_heading_source",
    "straight_camera_steering",
    "fusion_innovation_position_m",
    "fusion_innovation_yaw_deg",
    "fusion_correction_accepted",
    "du_error_px",
    "fov_current_margin_px",
    "fov_predicted_margin_px",
    "fov_guard_reason",
    "camera_marker_x_error_m",
    "camera_marker_x_filtered_m",
    "predicted_final_x_m",
    "predictive_lock_ready",
    "docking_path_locked",
    "docking_path_status",
    "docking_path_cross_track_m",
    "docking_path_heading_error_deg",
    "docking_path_lookahead_m",
    "docking_path_progress_m",
    "docking_path_reacquire_count",
    "docking_path_validation_passed",
    "tag_depth_m",
    "post_yaw_axis_refreshed",
    "post_yaw_axis_refresh_count",
    "post_yaw_axis_refresh_samples",
    "post_yaw_axis_position_spread_mm",
    "post_yaw_axis_yaw_spread_deg",
    "post_yaw_axis_position_inliers",
    "post_yaw_axis_yaw_inliers",
    "post_yaw_axis_shift_mm",
    "post_yaw_axis_yaw_shift_deg",
    "post_yaw_axis_reject_reason",
    "near_axis_refreshed",
    "near_axis_refresh_count",
    "near_axis_refresh_depth_m",
    "near_axis_position_spread_mm",
    "near_axis_yaw_spread_deg",
    "near_axis_position_inliers",
    "near_axis_yaw_inliers",
    "near_axis_joint_inliers",
    "near_axis_raw_position_spread_mm",
    "near_axis_raw_yaw_spread_deg",
    "near_axis_shift_mm",
    "near_axis_yaw_shift_deg",
    "near_axis_reject_reason",
    "continuous_axis_enabled",
    "continuous_axis_status",
    "continuous_axis_frozen",
    "continuous_axis_joint_inliers",
    "continuous_axis_position_spread_mm",
    "continuous_axis_yaw_spread_deg",
    "continuous_axis_candidate_delta_mm",
    "continuous_axis_candidate_yaw_delta_deg",
    "continuous_axis_applied_step_mm",
    "continuous_axis_applied_yaw_step_deg",
    "continuous_axis_adjustment_count",
    "continuous_axis_confirm_pending",
    "final_depth_target_m",
    "final_geometry_base_target_m",
    "final_base_wall_distance_m",
    "verification_axis_error_m",
    "verification_yaw_error_deg",
    "centerline_verified",
    "centerline_hold_elapsed_s",
    "centerline_hold_required_s",
    "yaw_verified",
    "yaw_hold_elapsed_s",
    "yaw_hold_required_s",
    "straight_axis_latched",
    "straight_only_locked",
    "final_rc_locked",
    "final_yaw_zero_locked",
    "final_rc_recovery_active",
    "final_rc_recovery_target_wall_m",
    "final_alignment_mode",
    "final_hold_elapsed_s",
    "final_hold_required_s",
    "final_stationary_confirmed",
    "final_stationary_position_span_mm",
    "final_stationary_yaw_span_deg",
    "final_stationary_wall_span_mm",
    "clearance_m",
    "target_v_mps",
    "target_w_rps",
    "sent_v_mps",
    "sent_w_rps",
    "motor_left_cmd_rpm",
    "motor_right_cmd_rpm",
    "seer_vx_mps",
    "seer_w_rps",
    "motor_enabled",
    "motor_flag_source",
    "electric_state",
    "motor_warning",
    "blocked",
    "block_reason",
    "blocked_event_count",
    "blocked_duration_ms",
    "hard_stop_latched",
    "motion_command_hz",
    "motion_command_duration_ms",
    "last_motion_dispatch_v_mps",
    "last_motion_dispatch_w_rps",
    "last_motion_dispatch_age_ms",
    "motion_ack_timeout_streak",
    "motion_tx_deferred",
    "motion_io_pending",
    "motion_io_age_ms",
    "motion_io_soft_timeout_count",
    "motion_io_abort_count",
    "visual_stop_pending",
    "visual_stop_age_ms",
    "visual_stop_last_result",
    "control_connected",
    "control_reconnect_count",
    "control_latency_ms",
    "control_last_error",
    "control_recovery_error_count",
    "control_recovery_last_error",
    "last_motion_error",
    "terminal_message",
    "emergency",
    "camera_loop_hz",
    "preview_fps_actual",
    "note",
)


class DockingSessionRecorder:
    """Non-blocking LIVE docking recorder.

    The control loop only enqueues tiny telemetry dictionaries and occasional
    preview frames.  CSV/video I/O and MJPEG encoding live on a daemon worker,
    so recording cannot drag the camera/control loop down when disk I/O stalls.
    The recorded video is the same RGB+Depth diagnostic view shown in WebUI,
    with an extra command band containing sent v/w, wheel RPM and measured
    SEER motion.  ``telemetry.csv`` keeps the high-rate values for analysis.
    """

    def __init__(
        self,
        root: Path,
        *,
        session_id: str,
        started_at: float,
        robot_ip: str,
        action_id: str,
        run_mode: str,
        config: Mapping[str, Any] | None,
    ) -> None:
        cfg = dict(config or {})
        self.enabled = bool(cfg.get("enabled", True))
        # LIVE marker docking uses run_mode=MARKER_LIVE.  Treat it exactly like
        # classic LIVE for recording; do not enable PREVIEW or offline rehearsal.
        self.dock_mode = "marker" if str(run_mode).upper() == "MARKER_LIVE" else "classic"
        if bool(cfg.get("live_only", True)) and str(run_mode).upper() not in {"LIVE", "MARKER_LIVE"}:
            self.enabled = False
        self.root = Path(root)
        self.session_id = str(session_id)
        self.started_at = float(started_at)
        self.robot_ip = str(robot_ip or "")
        self.action_id = str(action_id or "")
        self.run_mode = str(run_mode or "")
        self.video_fps = max(1.0, min(30.0, float(cfg.get("video_fps", 10.0))))
        self.session_name = ""
        self.session_dir: Path | None = None
        self.video_path: Path | None = None
        self.csv_path: Path | None = None
        self.meta_path: Path | None = None
        self.video_frames = 0
        self.video_drop_count = 0
        self.telemetry_rows = 0
        self.telemetry_drop_count = 0
        self.video_error = ""
        self.worker_error = ""
        self.storage_error = ""
        self.storage_note = ""
        self.final_marker_pose = None
        self._last_video_submit_mono = 0.0
        self._telemetry_q: queue.Queue[dict[str, Any]] = queue.Queue(maxsize=4096)
        self._video_q: queue.Queue[tuple[np.ndarray, dict[str, Any]]] = queue.Queue(maxsize=3)
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._final_meta: dict[str, Any] = {}
        # Short marker-axis-relative trajectory rendered into the recorded
        # Top-view. This is recorder-only state; it never feeds back into
        # control, so video drawing cannot affect docking behaviour.
        self._tracking_trail: deque[tuple[float, float]] = deque(maxlen=160)
        if not self.enabled:
            return

        started_kst = datetime.fromtimestamp(self.started_at, KST)
        stamp = started_kst.strftime("%Y%m%d-%H%M%S")
        self.session_name = f"{stamp}_{self.run_mode.lower()}_{self.session_id[:12]}"
        session_dir = self.root / started_kst.date().isoformat() / self.session_name
        try:
            session_dir.mkdir(parents=True, exist_ok=True)
        except OSError as dated_error:
            session_dir = self.root / self.session_name
            try:
                session_dir.mkdir(parents=True, exist_ok=True)
            except OSError as exc:
                # The optional recorder must not abort the camera preflight.
                self.enabled = False
                self.storage_error = f"도킹 기록 폴더 생성 실패 · 날짜별 위치 {dated_error} · 기존 위치 {exc}"
                print(f"[SEER CAMERA] {self.storage_error}", flush=True)
                return
            self.storage_note = f"날짜별 폴더 생성 실패로 기존 위치에 기록 중 · {dated_error}"
            print(f"[SEER CAMERA] {self.storage_note}", flush=True)
        self.session_dir = session_dir
        self.video_path = session_dir / "camera_commands.avi"
        self.csv_path = session_dir / "telemetry.csv"
        self.meta_path = session_dir / "session.json"
        self._write_meta(status="recording", phase="STARTING", message="LIVE docking recording started")
        self._thread = threading.Thread(
            target=self._worker,
            name=f"seer-docking-rec-{self.session_id[:8]}",
            daemon=True,
        )
        self._thread.start()

    def _meta_payload(self, **extra: Any) -> dict[str, Any]:
        payload = {
            "schema": 1,
            "session_id": self.session_id,
            "session_name": self.session_name,
            "started_at": self.started_at,
            "started_at_iso": datetime.fromtimestamp(self.started_at, KST).isoformat(timespec="milliseconds"),
            "robot_ip": self.robot_ip,
            "action_id": self.action_id,
            "run_mode": self.run_mode,
            "dock_mode": self.dock_mode,
            "recording_enabled": bool(self.enabled),
            "video_file": "camera_commands.avi" if self.enabled else "",
            "telemetry_file": "telemetry.csv" if self.enabled else "",
            "video_fps": self.video_fps,
            "video_frames": int(self.video_frames),
            "video_drop_count": int(self.video_drop_count),
            "telemetry_rows": int(self.telemetry_rows),
            "telemetry_drop_count": int(self.telemetry_drop_count),
            "video_error": self.video_error,
            "worker_error": self.worker_error,
            "storage_note": self.storage_note,
            **self._final_meta,
            **extra,
        }
        return payload

    def _write_meta(self, **extra: Any) -> None:
        if not self.enabled or self.meta_path is None:
            return
        try:
            atomic_write_json(self.meta_path, self._meta_payload(**extra), timeout_s=0.30)
        except (OSError, TimeoutError) as exc:
            self.storage_error = f"도킹 기록 세션 정보 저장 실패 · {exc}"
        else:
            self.storage_error = ""

    def status_fields(self) -> dict[str, Any]:
        return {
            "recording_enabled": bool(self.enabled),
            "recording_active": bool(self.enabled and self._thread is not None and self._thread.is_alive() and not self._stop.is_set()),
            "recording_session": self.session_name or "",
            "recording_video_fps": float(self.video_fps) if self.enabled else None,
            "recording_video_frames": int(self.video_frames),
            "recording_video_drop_count": int(self.video_drop_count),
            "recording_telemetry_rows": int(self.telemetry_rows),
            "recording_telemetry_drop_count": int(self.telemetry_drop_count),
            "recording_error": self.worker_error or self.video_error or self.storage_error or self.storage_note,
        }

    @staticmethod
    def _bool_cell(value: Any) -> int:
        return 1 if bool(value) else 0

    def log_telemetry(self, fields: Mapping[str, Any]) -> None:
        if not self.enabled or self._stop.is_set():
            return
        row = dict(fields)
        now = float(row.pop("timestamp_epoch_s", time.time()) or time.time())
        row["timestamp_epoch_s"] = f"{now:.6f}"
        row["timestamp_iso"] = datetime.fromtimestamp(now, KST).isoformat(timespec="milliseconds")
        row["elapsed_s"] = f"{max(0.0, now - self.started_at):.6f}"
        # Persist marker deviations and the EXACT controller reasons rather
        # than the generic AMR-axis fields from the legacy classic mode.
        # Pose gate is a diagnostics-only nested object in the status snapshot.
        gate = row.get("marker_target_gate")
        if isinstance(gate, Mapping):
            for csv_key, gate_key in (
                ("marker_dx_mm", "dx_mm"),
                ("marker_dz_mm", "dz_mm"),
                ("marker_dyaw_deg", "dyaw_deg"),
                ("marker_x_tolerance_mm", "x_tolerance_mm"),
                ("marker_z_tolerance_mm", "z_tolerance_mm"),
                ("marker_yaw_tolerance_deg", "yaw_tolerance_deg"),
                ("marker_target_ok", "ok"),
                ("marker_target_reason", "reason"),
            ):
                row.setdefault(csv_key, gate.get(gate_key))
        target = row.get("marker_target_saved")
        if isinstance(target, Mapping):
            for csv_key, key in (
                ("marker_target_x_m", "x_m"),
                ("marker_target_z_m", "z_m"),
                ("marker_target_yaw_deg", "yaw_deg"),
            ):
                row.setdefault(csv_key, target.get(key))
        row.setdefault("run_mode", self.run_mode)
        row.setdefault("dock_mode", self.dock_mode)
        for key in ("tag_visible", "tag_control_valid", "tag_display_held", "blocked", "emergency", "narrow_escape_active", "marker_target_ok", "marker_tracking_frame_valid", "marker_target_frame_valid", "motion_transmitted"):
            if key in row:
                row[key] = self._bool_cell(row[key])
        compact = {field: row.get(field, "") for field in _RECORD_CSV_FIELDS}
        try:
            self._telemetry_q.put_nowait(compact)
        except queue.Full:
            self.telemetry_drop_count += 1

    def submit_frame(self, frame: np.ndarray, fields: Mapping[str, Any]) -> None:
        if not self.enabled or self._stop.is_set() or frame is None or frame.size == 0:
            return
        now_mono = time.monotonic()
        if self._last_video_submit_mono and now_mono - self._last_video_submit_mono < (1.0 / self.video_fps) * 0.92:
            return
        self._last_video_submit_mono = now_mono
        item = (np.ascontiguousarray(frame.copy()), dict(fields))
        try:
            self._video_q.put_nowait(item)
        except queue.Full:
            # Prefer the newest view.  Throw away one stale queued video frame,
            # never a command sample, then enqueue the current frame.
            try:
                self._video_q.get_nowait()
                self.video_drop_count += 1
            except queue.Empty:
                pass
            try:
                self._video_q.put_nowait(item)
            except queue.Full:
                self.video_drop_count += 1

    def _annotate_record_frame(self, frame: np.ndarray, fields: Mapping[str, Any]) -> np.ndarray:
        import cv2

        h, w = frame.shape[:2]
        panel_w = 500
        band_h = 165 if self.dock_mode == "marker" else 140
        total_w = w + panel_w
        out = np.zeros((h + band_h, total_w, 3), dtype=np.uint8)
        out[:h, :w] = frame
        now = float(fields.get("frame_updated_at", fields.get("updated_at", time.time())) or time.time())
        elapsed = max(0.0, now - self.started_at)
        tag_state = "OK" if fields.get("tag_visible") and fields.get("tag_control_valid") else ("REJECT" if fields.get("tag_visible") else ("HOLD" if fields.get("tag_display_held") else "LOST"))

        def fval(key: str) -> float | None:
            value = fields.get(key)
            if value is None or value == "":
                return None
            try:
                number = float(value)
                return number if math.isfinite(number) else None
            except (TypeError, ValueError):
                return None

        def fnum(key: str, digits: int = 3, scale: float = 1.0, sign: bool = False) -> str:
            value = fval(key)
            if value is None:
                return "-"
            value *= scale
            return f"{value:{'+' if sign else ''}.{digits}f}"

        # Right-hand AMR tracking panel.  This is deliberately rendered by the
        # recorder rather than screen-captured from the browser, so replay stays
        # synchronized with the exact telemetry attached to each camera frame.
        panel_x0 = w
        cv2.rectangle(out, (panel_x0, 0), (total_w - 1, h - 1), (20, 28, 36), -1)
        cv2.putText(out, "AMR TRACK / TOP VIEW", (panel_x0 + 16, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.60, (235, 240, 245), 1, cv2.LINE_AA)

        axis_x = fval("axis_distance_m")
        axis_y = fval("axis_error_m")
        yaw_deg = fval("yaw_error_deg")
        head = fval("chassis_head_m") or 0.4791
        tail = fval("chassis_tail_m") or 0.4791
        body_w = fval("chassis_width_m") or 0.593
        if axis_x is not None and axis_y is not None and yaw_deg is not None:
            # ``yaw_error_deg`` is zero when AMR +X points *toward* the marker,
            # while the marker-axis Top View +X points from the marker toward
            # the AMR.  The physical chassis heading is therefore pi+yaw_error.
            # The browser Top View already uses this convention; keep recorded
            # replay arrows/body/block points identical instead of 180° flipped.
            yaw = math.pi + math.radians(yaw_deg)
            wall_px = panel_x0 + 55
            cy = int(h * 0.52)
            usable_x = panel_w - 95
            scale_x = usable_x / max(1.20, axis_x + 0.35)
            scale_y = max(70.0, min(190.0, (h - 100) / max(0.90, body_w * 2.5)))
            scale = max(70.0, min(scale_x, scale_y))

            # Marker wall and frozen/fresh centre axis.
            cv2.line(out, (wall_px, 48), (wall_px, h - 44), (225, 232, 240), 3, cv2.LINE_AA)
            cv2.rectangle(out, (wall_px - 6, cy - 15), (wall_px + 6, cy + 15), (40, 205, 95), -1)
            cv2.line(out, (wall_px, cy), (total_w - 28, cy), (40, 205, 95), 1, cv2.LINE_AA)
            cv2.putText(out, "marker axis", (wall_px + 10, cy - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (80, 220, 125), 1, cv2.LINE_AA)

            bx = wall_px + int(axis_x * scale)
            by = cy - int(axis_y * scale)
            # Keep a short visual trail of the AMR rotation centre so the
            # recorded video shows how the robot actually converged onto the
            # marker axis, not just a sequence of isolated snapshots.
            if not self._tracking_trail or math.hypot(
                axis_x - self._tracking_trail[-1][0],
                axis_y - self._tracking_trail[-1][1],
            ) >= 0.002:
                self._tracking_trail.append((axis_x, axis_y))
            if len(self._tracking_trail) >= 2:
                trail_pts = np.asarray([
                    [wall_px + int(tx * scale), cy - int(ty * scale)]
                    for tx, ty in self._tracking_trail
                ], dtype=np.int32)
                cv2.polylines(out, [trail_pts], False, (95, 95, 95), 1, cv2.LINE_AA)
            c, ss = math.cos(yaw), math.sin(yaw)
            corners_local = [(head, body_w/2), (head, -body_w/2), (-tail, -body_w/2), (-tail, body_w/2)]
            poly = []
            for lx, ly in corners_local:
                wx = axis_x + c * lx - ss * ly
                wy = axis_y + ss * lx + c * ly
                poly.append([wall_px + int(wx * scale), cy - int(wy * scale)])
            cv2.polylines(out, [np.asarray(poly, dtype=np.int32)], True, (75, 175, 245), 2, cv2.LINE_AA)
            cv2.circle(out, (bx, by), 5, (245, 205, 75), -1)
            fx = bx + int(math.cos(yaw) * 0.32 * scale)
            fy = by - int(math.sin(yaw) * 0.32 * scale)
            cv2.arrowedLine(out, (bx, by), (fx, fy), (245, 205, 75), 2, cv2.LINE_AA, tipLength=0.25)

            # Mark the LiDAR-estimated blocker at its actual robot-local point.
            block_lx = fval("blocked_obstacle_x_m")
            block_ly = fval("blocked_obstacle_y_m")
            block_zone = str(fields.get("blocked_obstacle_zone", "") or "")
            if block_lx is not None and block_ly is not None and (fields.get("blocked") or fields.get("narrow_escape_active")):
                ox = axis_x + c * block_lx - ss * block_ly
                oy = axis_y + ss * block_lx + c * block_ly
                opx = wall_px + int(ox * scale)
                opy = cy - int(oy * scale)
                cv2.circle(out, (opx, opy), 10, (0, 55, 255), 3, cv2.LINE_AA)
                cv2.drawMarker(out, (opx, opy), (0, 55, 255), cv2.MARKER_TILTED_CROSS, 18, 2, cv2.LINE_AA)
                cv2.putText(out, f"BLOCK {block_zone or '?'}", (max(panel_x0 + 8, opx - 70), max(48, opy - 14)), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (70, 90, 255), 1, cv2.LINE_AA)

            mode = "NARROW ESCAPE" if fields.get("narrow_escape_active") else str(fields.get("phase", "-"))
            cv2.putText(out, f"{mode}", (panel_x0 + 16, h - 72), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (235, 235, 235), 1, cv2.LINE_AA)
            cv2.putText(out, f"X={axis_x:.3f}m  Y={axis_y*1000:+.1f}mm  yaw={yaw_deg:+.2f}deg", (panel_x0 + 16, h - 50), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (210, 220, 230), 1, cv2.LINE_AA)
            cv2.putText(out, f"LF={fnum('lidar_front_left_clearance_m')} RF={fnum('lidar_front_right_clearance_m')} LR={fnum('lidar_rear_left_clearance_m')} RR={fnum('lidar_rear_right_clearance_m')} m", (panel_x0 + 16, h - 28), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (175, 195, 210), 1, cv2.LINE_AA)
        else:
            cv2.putText(out, "waiting for marker-axis pose", (panel_x0 + 18, 64), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (150, 165, 180), 1, cv2.LINE_AA)

        lines = [
            f"REC {elapsed:7.2f}s  {self.run_mode}  PHASE={fields.get('phase','-')}  TAG={tag_state}",
            f"POSE x={fnum('axis_distance_m')}m  y={fnum('axis_error_m',1,1000.0,True)}mm  yaw={fnum('yaw_error_deg',2,1.0,True)}deg  camX={fnum('camera_marker_x_error_m',1,1000.0,True)}mm  depth={fnum('tag_depth_m')}m",
            f"CMD target v/w={fnum('target_v_mps')}/{fnum('target_w_rps')}  sent={fnum('sent_v_mps')}/{fnum('sent_w_rps')}  motor L/R={fnum('motor_left_cmd_rpm',1)}/{fnum('motor_right_cmd_rpm',1)} rpm",
            f"SEER vx/w={fnum('seer_vx_mps')}/{fnum('seer_w_rps')}  SAFETY blocked={1 if fields.get('blocked') else 0} emergency={1 if fields.get('emergency') else 0}  block={fields.get('blocked_obstacle_zone','-') or '-'}",
            f"LIDAR front={fnum('lidar_forward_clearance_m')}m  escape={1 if fields.get('narrow_escape_active') else 0} {fields.get('narrow_escape_zone','') or ''}  advance={fnum('narrow_escape_distance_m')}m gain={fnum('narrow_escape_clearance_gain_m')}m try={fields.get('narrow_escape_attempt_count',0)} total={fnum('narrow_escape_total_distance_m')}m",
        ]
        if self.dock_mode == "marker":
            goal_gate = fields.get("marker_target_gate") or {}
            if not isinstance(goal_gate, Mapping):
                goal_gate = {}
            lines.append(
                f"MARKER dX={fnum('marker_dx_mm',2,1.0,True) if fields.get('marker_dx_mm') is not None else goal_gate.get('dx_mm', '-')}mm "
                f"dZ={fnum('marker_dz_mm',2,1.0,True) if fields.get('marker_dz_mm') is not None else goal_gate.get('dz_mm', '-')}mm "
                f"dYaw={fnum('marker_dyaw_deg',2,1.0,True) if fields.get('marker_dyaw_deg') is not None else goal_gate.get('dyaw_deg', '-')}deg "
                f"PNP={fields.get('marker_tracking_quality','-')} "
                f"AGE={fnum('marker_display_age_ms',0)}ms "
                f"STOP={fields.get('marker_safety_gate_reason','-')}"
            )
        y0 = h + 20
        cv2.circle(out, (12, h + 15), 5, (0, 0, 255), -1)
        for index, text in enumerate(lines):
            cv2.putText(out, text, (24 if index == 0 else 9, y0 + index * 24), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (235, 235, 235), 1, cv2.LINE_AA)
        return out

    def _worker(self) -> None:
        if not self.enabled or self.csv_path is None or self.video_path is None:
            return
        writer = None
        csv_file = None
        csv_writer = None
        last_flush = time.monotonic()
        try:
            import cv2

            csv_file = self.csv_path.open("w", encoding="utf-8-sig", newline="", buffering=64 * 1024)
            csv_writer = csv.DictWriter(csv_file, fieldnames=list(_RECORD_CSV_FIELDS), extrasaction="ignore")
            csv_writer.writeheader()
            while not self._stop.is_set() or not self._telemetry_q.empty() or not self._video_q.empty():
                did_work = False
                for _ in range(96):
                    try:
                        row = self._telemetry_q.get_nowait()
                    except queue.Empty:
                        break
                    csv_writer.writerow(row)
                    self.telemetry_rows += 1
                    did_work = True
                try:
                    frame, fields = self._video_q.get(timeout=0.015 if not did_work else 0.0)
                except queue.Empty:
                    frame = None
                    fields = None
                if frame is not None and fields is not None:
                    recorded = self._annotate_record_frame(frame, fields)
                    vh, vw = recorded.shape[:2]
                    if writer is None:
                        fourcc = cv2.VideoWriter_fourcc(*"MJPG")
                        writer = cv2.VideoWriter(str(self.video_path), fourcc, self.video_fps, (vw, vh))
                        if not writer.isOpened():
                            self.video_error = "OpenCV MJPG VideoWriter could not open camera_commands.avi"
                            writer.release()
                            writer = None
                    if writer is not None:
                        writer.write(recorded)
                        self.video_frames += 1
                    did_work = True
                if csv_file is not None and time.monotonic() - last_flush >= 0.5:
                    csv_file.flush()
                    last_flush = time.monotonic()
                if not did_work:
                    time.sleep(0.004)
        except Exception as exc:
            self.worker_error = f"{type(exc).__name__}: {exc}"
        finally:
            if writer is not None:
                try:
                    writer.release()
                except Exception:
                    pass
            if csv_file is not None:
                try:
                    csv_file.flush()
                    csv_file.close()
                except Exception:
                    pass

    def finish(self, *, status: str, phase: str, message: str, stop_result: str = "") -> None:
        if not self.enabled:
            return
        self._final_meta = {
            "status": str(status),
            "phase": str(phase),
            "message": str(message),
            "stop_result": str(stop_result or ""),
            "ended_at": time.time(),
        }
        self._final_meta["ended_at_iso"] = datetime.fromtimestamp(float(self._final_meta["ended_at"]), KST).isoformat(timespec="milliseconds")
        self._final_meta["duration_s"] = max(0.0, float(self._final_meta["ended_at"]) - self.started_at)
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=4.0)
            if self._thread.is_alive():
                self.worker_error = self.worker_error or "recording worker did not stop within 4s"
        self._write_meta()
        if self.final_marker_pose is not None:
            write_report(self.session_dir, self.final_marker_pose)


def _matrix4(config: Mapping[str, Any], key: str) -> np.ndarray:
    value = np.asarray(config[key], dtype=float)
    if value.shape != (4, 4):
        raise ValueError(f"{key} must be a 4x4 matrix")
    return value


def _mount_transform(cfg: Mapping[str, Any]) -> np.ndarray:
    mount = cfg.get("camera_mount")
    if isinstance(mount, Mapping):
        return camera_mount_transform(
            mount.get("xyz_m", (0.0, 0.0, 0.0)),
            [math.radians(float(value)) for value in mount.get("rpy_deg", (0.0, 0.0, 0.0))],
        )
    return _matrix4(cfg, "t_base_camera")


def _runtime_paths() -> tuple[Path, Path]:
    status_override = str(os.getenv("SEER_DOCKING_STATUS_PATH", "") or "").strip()
    preview_override = str(os.getenv("SEER_DOCKING_PREVIEW_PATH", "") or "").strip()
    if status_override and preview_override:
        return Path(status_override), Path(preview_override)
    status_cache = str(os.getenv("SEER_STATUS_CACHE_PATH", "") or "").strip()
    if status_cache:
        base = Path(status_cache).parent
    else:
        runtime_root = str(os.getenv("SEER_RUNTIME_ROOT", "") or "").strip()
        base = Path(runtime_root) if runtime_root else Path.cwd() / "runtime"
    return (
        Path(status_override) if status_override else base / "seer-docking-status.json",
        Path(preview_override) if preview_override else base / "seer-docking-preview.jpg",
    )


def _seer_map_pose(vehicle: Any) -> tuple[tuple[float, float, float] | None, float | None]:
    """Return current SEER localization pose in SI units and normalized score."""

    try:
        raw_x = float(getattr(vehicle, "_x"))
        raw_y = float(getattr(vehicle, "_y"))
        raw_th = float(getattr(vehicle, "_th"))
        to_m = getattr(vehicle, "position_to_native", None)
        to_rad = getattr(vehicle, "angle_to_native", None)
        pose = (
            float(to_m(raw_x) if callable(to_m) else raw_x),
            float(to_m(raw_y) if callable(to_m) else raw_y),
            float(to_rad(raw_th) if callable(to_rad) else raw_th),
        )
    except (TypeError, ValueError, AttributeError):
        return None, None
    if not all(math.isfinite(v) for v in pose):
        return None, None
    raw_score = getattr(vehicle, "_localization_score", None)
    score: float | None
    try:
        score = float(raw_score)
        if not math.isfinite(score):
            score = None
        elif score > 1.0:
            score = score / 100.0
        score = None if score is None else float(np.clip(score, 0.0, 1.0))
    except (TypeError, ValueError):
        score = None
    return pose, score


def _xy_point(item: Any) -> list[float] | None:
    """Normalize one SEER laser point into ``[world_x, world_y]`` when possible."""

    if isinstance(item, Mapping):
        x = item.get("x", item.get("X"))
        y = item.get("y", item.get("Y"))
        if x is None or y is None:
            return None
    elif isinstance(item, (list, tuple)) and len(item) >= 2:
        x, y = item[0], item[1]
    else:
        return None
    try:
        px, py = float(x), float(y)
    except (TypeError, ValueError):
        return None
    if not (math.isfinite(px) and math.isfinite(py)):
        return None
    return [px, py]


def _points_from_sequence(value: Any) -> list[list[float]]:
    """Extract a flat XY point list from a known point-cloud sequence shape."""

    if not isinstance(value, (list, tuple)):
        return []
    direct: list[list[float]] = []
    for item in value:
        point = _xy_point(item)
        if point is not None:
            direct.append(point)
    if direct:
        return direct

    # Newer RoboKit builds may expose ``lasers`` as one list per physical
    # scanner.  Recurse only through list/dict containers; scalar metadata is
    # deliberately ignored.
    nested: list[list[float]] = []
    for item in value:
        if isinstance(item, (list, tuple)):
            nested.extend(_points_from_sequence(item))
        elif isinstance(item, Mapping):
            for key in (
                "laser_beams", "laserBeams", "points", "point_cloud", "pointCloud",
                "beams", "data", "scan", "cloud",
            ):
                if key in item:
                    nested.extend(_points_from_sequence(item.get(key)))
                    if nested:
                        break
    return nested


def _points_from_cloud_value(value: Any) -> list[list[float]]:
    """Extract XY points from one *known sensor field*.

    Newer SRC builds can expose a 2-D scan as ``laser_beams`` or a scanner
    cloud as ``beams3D``/``mid360``.  We intentionally recurse only after a
    sensor field name has been matched so arbitrary status arrays (DI/DO,
    task lists, etc.) can never be mistaken for LiDAR geometry.
    """

    point = _xy_point(value)
    if point is not None:
        return [point]
    if isinstance(value, (list, tuple)):
        return _points_from_sequence(value)
    if isinstance(value, Mapping):
        for key in (
            "laser_beams", "laserBeams", "lasers", "points", "point_cloud",
            "pointCloud", "beams", "beams3D", "beams_3d", "mid360",
            "mid360_beams", "data", "scan", "cloud",
        ):
            if key not in value:
                continue
            points = _points_from_cloud_value(value.get(key))
            if points:
                return points
    return []


def _robot_local_to_world_xy(
    local_x: float,
    local_y: float,
    robot_map_pose: tuple[float, float, float],
) -> list[float]:
    """Convert one robot-local LiDAR point to SEER world/map coordinates."""

    rx, ry, yaw = (float(robot_map_pose[0]), float(robot_map_pose[1]), float(robot_map_pose[2]))
    c, s = math.cos(yaw), math.sin(yaw)
    return [
        rx + c * float(local_x) - s * float(local_y),
        ry + s * float(local_x) + c * float(local_y),
    ]


def _classic_gui_polar_laser_points(
    lasers: Any,
    *,
    robot_map_pose: tuple[float, float, float] | None,
) -> list[list[float]]:
    """Decode the ``lasers[].beams[]`` schema used by the old map GUI.

    That GUI receives each valid beam as ``angle`` in degrees and ``dist`` in
    metres, applies ``install_info`` (x/y/yaw), then treats the result as a
    robot-local point.  The docking wall fitter consumes world points, so this
    function performs the final robot-local -> world transform as well.
    """

    if robot_map_pose is None or not isinstance(lasers, (list, tuple)):
        return []
    points: list[list[float]] = []
    for laser in lasers:
        if not isinstance(laser, Mapping):
            continue
        install = laser.get("install_info", laser.get("installInfo", {}))
        if not isinstance(install, Mapping):
            install = {}
        try:
            install_x = float(install.get("x", 0.0) or 0.0)
            install_y = float(install.get("y", 0.0) or 0.0)
            install_yaw_deg = float(install.get("yaw", 0.0) or 0.0)
        except (TypeError, ValueError):
            continue
        if not all(math.isfinite(v) for v in (install_x, install_y, install_yaw_deg)):
            continue
        install_yaw = math.radians(install_yaw_deg)
        ci, si = math.cos(install_yaw), math.sin(install_yaw)
        beams = laser.get("beams", [])
        if not isinstance(beams, (list, tuple)):
            continue
        for beam in beams:
            if not isinstance(beam, Mapping):
                continue
            # The old GUI only plotted valid beams.  Some firmware omits the
            # flag, in which case a finite positive distance is sufficient.
            if "valid" in beam and not bool(beam.get("valid")):
                continue
            try:
                angle_deg = float(beam.get("angle"))
                dist = float(beam.get("dist"))
            except (TypeError, ValueError):
                continue
            if not (math.isfinite(angle_deg) and math.isfinite(dist)) or dist <= 0.0:
                continue
            angle = math.radians(angle_deg)
            bx = math.cos(angle) * dist
            by = math.sin(angle) * dist
            local_x = ci * bx - si * by + install_x
            local_y = si * bx + ci * by + install_y
            points.append(_robot_local_to_world_xy(local_x, local_y, robot_map_pose))
    return points


def _extract_laser_points(
    payload: Any,
    *,
    robot_map_pose: tuple[float, float, float] | None = None,
) -> tuple[list[list[float]], str]:
    """Accept classic GUI polar, world-XY and newer 3-D RoboKit schemas."""

    if not isinstance(payload, Mapping):
        return [], "non-mapping"

    # Public NetProtocol API 1009/1101 ``laser_beams`` points are world XY.
    for key in ("laser_beams", "laserBeams"):
        if key in payload:
            points = _points_from_cloud_value(payload.get(key))
            if points:
                return points, key

    # The user's older map GUI used another API-1009 shape: one entry per
    # physical laser, with robot-local polar beams and installation offsets.
    # First preserve compatibility with newer ``lasers[].points`` wrappers;
    # then decode the polar form exactly as the GUI did.
    if "lasers" in payload:
        points = _points_from_cloud_value(payload.get("lasers"))
        if points:
            return points, "lasers"
        points = _classic_gui_polar_laser_points(
            payload.get("lasers"), robot_map_pose=robot_map_pose
        )
        if points:
            return points, "lasers.polar_beams_world"

    # Some current controller builds do not populate classic ``laser_beams``
    # for a 3-D/Mid-360 scanner.  API 1100 can expose these heavier fields when
    # their return_* switches are enabled.  Only X/Y are needed for wall fitting.
    for key in (
        "beams3D", "beams_3d", "mid360", "mid360_beams",
        "point_cloud", "pointCloud", "cloud",
    ):
        if key in payload:
            points = _points_from_cloud_value(payload.get(key))
            if points:
                return points, key

    # Compatibility wrappers used by some controller/plugin generations.
    for wrapper in ("data", "result", "status", "payload"):
        child = payload.get(wrapper)
        if isinstance(child, Mapping):
            points, schema = _extract_laser_points(child, robot_map_pose=robot_map_pose)
            if points:
                return points, f"{wrapper}.{schema}"
    return [], "missing"


def _sensor_shape(value: Any) -> str:
    if value is None:
        return "null"
    if isinstance(value, Mapping):
        return f"object[{len(value)}]"
    if isinstance(value, (list, tuple)):
        return f"array[{len(value)}]"
    return type(value).__name__


def _laser_response_diagnostic(payload: Any) -> str:
    """Compact, UI-safe summary of what the controller actually returned."""

    if not isinstance(payload, Mapping):
        return f"response={type(payload).__name__}"
    interesting = []
    lowered_tokens = ("laser", "lidar", "beam", "mid360", "cloud", "scan")
    for key, value in payload.items():
        name = str(key)
        if any(token in name.lower() for token in lowered_tokens):
            interesting.append(f"{name}:{_sensor_shape(value)}")
    ret = payload.get("ret_code", payload.get("ret_core", "-"))
    err = str(payload.get("err_msg", "") or "").replace("\n", " ").strip()
    if len(err) > 80:
        err = err[:77] + "..."
    sensor = ",".join(interesting[:12]) or "no-laser-fields"
    return f"ret={ret} {sensor}" + (f" err={err}" if err else "")


def _extract_netprotocol_laser_step(payload: Any) -> int | None:
    if not isinstance(payload, Mapping):
        return None
    plugin = payload.get("NetProtocol")
    if not isinstance(plugin, Mapping):
        # A few builds wrap parameter data.
        for wrapper in ("data", "result", "status"):
            child = payload.get(wrapper)
            if isinstance(child, Mapping):
                value = _extract_netprotocol_laser_step(child)
                if value is not None:
                    return value
        return None
    raw = plugin.get("laserStep")
    if isinstance(raw, Mapping):
        raw = raw.get("value")
    try:
        value = int(raw)
    except (TypeError, ValueError):
        return None
    return max(0, value)


async def _query_netprotocol_laser_step(vehicle: Any) -> tuple[int | None, str]:
    """Read NetProtocol.laserStep once for diagnostics.

    API 1009's explicit ``step`` overrides this parameter, but seeing it in the
    UI is useful to distinguish a controller configuration issue from a sensor
    exposure issue.
    """

    cached = getattr(vehicle, "_docking_laser_step_diag", None)
    if isinstance(cached, tuple) and len(cached) == 2:
        return cached
    conn = getattr(vehicle, "_ports", {}).get(ApiPort.STATE)
    if conn is None:
        result = (None, "STATE unavailable")
        setattr(vehicle, "_docking_laser_step_diag", result)
        return result
    try:
        response = await conn.request(
            int(ApiNumber.STATUS_PARAMS),
            {"plugin": "NetProtocol", "param": "laserStep"},
            timeout=1.2,
        )
        value = _extract_netprotocol_laser_step(response)
        result = (value, _laser_response_diagnostic(response))
    except Exception as exc:
        result = (None, f"API1400 {type(exc).__name__}: {exc}")
    setattr(vehicle, "_docking_laser_step_diag", result)
    return result


async def _request_laser_points(vehicle: Any, *, step: int = 8) -> dict[str, Any]:
    """Fetch real LiDAR points across RoboKit controller generations.

    The dedicated, documented API 1009 is tried with raw sampling first.  If a
    controller has a Mid-360/3-D scanner and intentionally leaves classic
    ``laser_beams`` empty, API 1100 is also probed with the newer heavy-sensor
    return switches enabled.  A successful source is cached so ordinary polling
    goes back to one request per sample.
    """

    started = time.monotonic()
    conn = getattr(vehicle, "_ports", {}).get(ApiPort.STATE)
    if conn is None:
        return {
            "ok": False,
            "error": "STATE port unavailable",
            "latency_ms": 0.0,
            "points": [],
            "source": "-",
            "schema": "-",
            "attempts": [],
            "diagnostics": [],
            "laser_step_param": None,
        }

    requested_step = max(0, int(step))
    hint = str(getattr(vehicle, "_docking_laser_source_hint", "") or "")
    laser_step_param, laser_step_diag = await _query_netprotocol_laser_step(vehicle)

    # ``None`` and ``{}`` both serialize as a zero-length data section in this
    # client, matching the protocol's "JSON data: none" requests.
    sensor_all1_body: Mapping[str, Any] = {
        "keys": [
            "laser_beams", "lasers", "beams3D", "mid360",
            "point_cloud", "pointCloud", "cloud",
        ],
        "return_laser": True,
        "return_beams3D": True,
        "return_mid360": True,
    }

    requests: dict[str, tuple[int, Mapping[str, Any] | None]] = {
        # Match the older map-edit GUI first.  On the user's controller this
        # path can return ``lasers[].beams[]`` with angle/dist/install_info.
        "API1009_GUI_CLASSIC": (int(ApiNumber.STATUS_LASER), {"return_beams3D": False}),
        # Raw/all beams fallbacks. RoboKit docs define step 0 or 1 as no sampling.
        "API1009_STEP1": (int(ApiNumber.STATUS_LASER), {"step": 1}),
        "API1009_STEP0": (int(ApiNumber.STATUS_LASER), {"step": 0}),
        # Also test the configured/default path because some firmware rejects 0.
        "API1009_CONFIG": (int(ApiNumber.STATUS_LASER), None),
        "API1009_REQUESTED": (int(ApiNumber.STATUS_LASER), {"step": requested_step}),
        # all2 officially includes the 1009 payload on classic NetProtocol.
        "API1101_ALL2": (int(ApiNumber.STATUS_ALL2), None),
        # Current builds may gate 3-D/Mid-360 data behind these switches.
        "API1100_SENSOR_FLAGS": (
            int(ApiNumber.STATUS_ALL1),
            {"return_laser": True, "return_beams3D": True, "return_mid360": True},
        ),
        "API1100_SENSOR_KEYS": (int(ApiNumber.STATUS_ALL1), sensor_all1_body),
        "API1100_ALL1": (int(ApiNumber.STATUS_ALL1), None),
    }

    order: list[str] = []
    if hint in requests:
        order.append(hint)
    for name in (
        "API1009_GUI_CLASSIC", "API1009_STEP1", "API1009_STEP0", "API1009_CONFIG",
        "API1009_REQUESTED", "API1101_ALL2", "API1100_SENSOR_FLAGS",
        "API1100_SENSOR_KEYS", "API1100_ALL1",
    ):
        if name not in order:
            order.append(name)

    attempts: list[str] = []
    diagnostics: list[str] = [
        f"API1400 laserStep={laser_step_param if laser_step_param is not None else '-'} ({laser_step_diag})"
    ]
    last_error = ""
    for name in order:
        api, body = requests[name]
        req_started = time.monotonic()
        try:
            response = await conn.request(api, None if body is None else dict(body), timeout=1.8)
        except Exception as exc:
            last_error = f"{name}: {type(exc).__name__}: {exc}"
            attempts.append(f"{name}=ERR")
            diagnostics.append(last_error)
            continue

        laser_map_pose, _ = _seer_map_pose(vehicle)
        points, schema = _extract_laser_points(response, robot_map_pose=laser_map_pose)
        elapsed_ms = 1000.0 * (time.monotonic() - req_started)
        diag = _laser_response_diagnostic(response)
        diagnostics.append(f"{name} {diag}")
        if points:
            setattr(vehicle, "_docking_laser_source_hint", name)
            return {
                "ok": True,
                "error": "",
                "latency_ms": 1000.0 * (time.monotonic() - started),
                "request_latency_ms": elapsed_ms,
                "points": points,
                "source": name,
                "schema": schema,
                "attempts": attempts + [f"{name}={len(points)}"],
                "diagnostics": diagnostics,
                "laser_step_param": laser_step_param,
                "response_keys": sorted(str(k) for k in response.keys()) if isinstance(response, Mapping) else [],
            }

        attempts.append(f"{name}=0")
        keys = sorted(str(k) for k in response.keys()) if isinstance(response, Mapping) else []
        sensor_keys = [
            key for key in keys
            if any(token in key.lower() for token in ("laser", "lidar", "beam", "mid360", "cloud", "scan"))
        ]
        key_text = ",".join(sensor_keys[:16]) or ",".join(keys[:18]) or "-"
        last_error = f"{name}: no usable LiDAR XY points (keys={key_text}; {diag})"

        # A remembered source has stopped working. Drop the hint immediately so
        # this same cycle can probe the compatibility fallbacks.
        if hint == name:
            try:
                delattr(vehicle, "_docking_laser_source_hint")
            except AttributeError:
                pass
            hint = ""

    return {
        "ok": False,
        "error": last_error or "No RoboKit LiDAR source returned usable points",
        "latency_ms": 1000.0 * (time.monotonic() - started),
        "points": [],
        "source": "NETPROTOCOL_EMPTY",
        "schema": "-",
        "attempts": attempts,
        "diagnostics": diagnostics,
        "laser_step_param": laser_step_param,
        "retry_after_s": 2.0,
    }


def default_config_path() -> Path:
    override = str(os.getenv("SEER_DOCKING_CONFIG_PATH", "") or "").strip()
    if override:
        return Path(override)
    return Path(__file__).resolve().parents[2] / "config" / "docking.json"


def _atomic_json(path: Path, payload: Mapping[str, Any]) -> None:
    # WebUI and Adapter are separate Windows processes.  Coordinate the
    # shared runtime file so os.replace never races a WebUI reader.
    atomic_write_json(path, payload, timeout_s=0.20)


async def _request_imu_attitude(vehicle: Any) -> dict[str, Any]:
    """Fetch SEER chassis yaw/roll/pitch from RoboKit status API 1014.

    API 1014 is a no-JSON-data request.  The docking loop owns no extra TCP
    socket; it reuses the Adapter's serialized STATE connection exactly like
    the LiDAR polling path.
    """

    started = time.monotonic()
    conn = getattr(vehicle, "_ports", {}).get(ApiPort.STATE)
    if conn is None:
        return {
            "ok": False, "error": "STATE port unavailable", "latency_ms": 0.0,
            "attitude": None, "source": "API1014", "schema": "-",
        }
    try:
        response = await conn.request(int(ApiNumber.STATUS_IMU), None, timeout=1.2)
    except Exception as exc:
        return {
            "ok": False,
            "error": f"API1014 {type(exc).__name__}: {exc}",
            "latency_ms": 1000.0 * (time.monotonic() - started),
            "attitude": None,
            "source": "API1014",
            "schema": "-",
        }
    attitude = parse_seer_imu_attitude(response)
    if attitude is None:
        keys = sorted(str(k) for k in response.keys()) if isinstance(response, Mapping) else []
        return {
            "ok": False,
            "error": f"API1014 returned no usable yaw/roll/pitch (keys={','.join(keys[:16]) or '-'})",
            "latency_ms": 1000.0 * (time.monotonic() - started),
            "attitude": None,
            "source": "API1014",
            "schema": "missing",
        }
    return {
        "ok": True,
        "error": "",
        "latency_ms": 1000.0 * (time.monotonic() - started),
        "attitude": attitude,
        "source": "API1014",
        "schema": attitude.schema,
    }


def read_docking_status(path: Path, *, max_age_sec: float = 5.0) -> dict[str, Any]:
    try:
        payload = read_json_locked(Path(path), timeout_s=0.05)
    except (OSError, ValueError, json.JSONDecodeError, TimeoutError):
        return {"schema": 1, "status": "idle", "phase": "IDLE", "message": "도킹 실행 기록 없음"}
    if not isinstance(payload, dict):
        return {"schema": 1, "status": "idle", "phase": "IDLE", "message": "도킹 상태 형식 오류"}
    try:
        age = max(0.0, time.time() - float(payload.get("updated_at", 0.0) or 0.0))
    except (TypeError, ValueError):
        age = float("inf")
    payload["age_sec"] = age
    if payload.get("status") in {"starting", "running"} and age > max_age_sec:
        payload = dict(payload)
        payload.update(status="stale", phase="STALE", message="도킹 heartbeat가 끊겼습니다")
    return payload


def _write_preview(path: Path, frame: np.ndarray, *, jpeg_quality: int = 78) -> None:
    import cv2

    path.parent.mkdir(parents=True, exist_ok=True)
    quality = max(45, min(95, int(jpeg_quality)))
    ok, encoded = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
    if not ok:
        return
    atomic_write_bytes(path, encoded.tobytes(), timeout_s=0.08)


def _validate_depth(
    detection: TagDetection,
    depth_m: np.ndarray | None,
    depth_cfg: Mapping[str, Any],
) -> tuple[bool, float | None, str]:
    center = np.asarray(detection.corners_px, dtype=float).mean(axis=0)
    tag_depth = median_depth_at_pixel(
        depth_m,
        center,
        radius_px=int(depth_cfg.get("tag_patch_radius_px", 6)),
        min_valid_m=float(depth_cfg.get("min_valid_m", 0.12)),
        max_valid_m=float(depth_cfg.get("max_valid_m", 6.0)),
    )
    required = bool(depth_cfg.get("require_valid_tag_depth", True))
    if tag_depth is None:
        return (not required), None, "tag depth missing"
    pnp_depth = float(detection.t_camera_marker[2, 3])
    tolerance = max(
        float(depth_cfg.get("tag_depth_tolerance_m", 0.15)),
        float(depth_cfg.get("tag_depth_tolerance_ratio", 0.10)) * pnp_depth,
    )
    error = abs(tag_depth - pnp_depth)
    if error > tolerance:
        return False, tag_depth, f"PnP/depth mismatch {error:.3f}m > {tolerance:.3f}m"
    return True, tag_depth, "depth valid"


def _phase_name(controller: Any) -> str:
    phase = getattr(controller, "phase", "UNKNOWN")
    return phase.name if hasattr(phase, "name") else str(phase)


def _motor_status_snapshot(vehicle: Any) -> tuple[bool, str, Any]:
    """Return cached motor flag plus the field that produced it.

    On some SEER 3.4 controller variants STATUS 1100 can expose ``electric``
    as false even though open-loop CONTROL motion is available.  Explicit
    ``motor_flag``/``motor_enabled``/``motor_enable_status`` values are still
    treated as authoritative safety information.
    """

    enabled = bool(getattr(vehicle, "_motor_flag", True))
    source = str(getattr(vehicle, "_motor_flag_source", "legacy") or "legacy")
    electric = getattr(vehicle, "_electric_state", None)
    return enabled, source, electric


def _motion_command_observed_in_state(
    vehicle: Any,
    cmd: VelocityCommand,
    *,
    linear_eps_mps: float = 0.003,
    angular_eps_rps: float = math.radians(0.08),
) -> tuple[bool, float, float]:
    """STATE 속도가 최신 명령과 같은 방향으로 반영됐는지 보조 확인한다.

    Wi-Fi에서 CONTROL 응답 패킷만 유실되고 명령 자체는 로봇에 도착하는 경우가
    실물 시험에서 반복됐다. STATE가 계속 신선할 때만 이 값을 ACK의 보조 증거로
    사용하며, emergency/blocked/stale 안전 판정은 별도로 계속 fail-closed 한다.
    """

    try:
        actual_v = float(getattr(vehicle, "_vx", 0.0) or 0.0)
        actual_w = float(getattr(vehicle, "_w", 0.0) or 0.0)
    except (TypeError, ValueError):
        return False, 0.0, 0.0

    target_v = float(cmd.v)
    target_w = float(cmd.omega)

    if abs(target_v) <= linear_eps_mps:
        linear_ok = abs(actual_v) <= max(linear_eps_mps * 2.0, 0.006)
    else:
        linear_ok = (actual_v * target_v) > 0.0 and abs(actual_v) >= min(abs(target_v) * 0.25, 0.006)

    if abs(target_w) <= angular_eps_rps:
        angular_ok = abs(actual_w) <= max(angular_eps_rps * 2.0, math.radians(0.25))
    else:
        angular_ok = (actual_w * target_w) > 0.0 and abs(actual_w) >= min(abs(target_w) * 0.25, math.radians(0.08))

    return bool(linear_ok and angular_ok), actual_v, actual_w


def _vehicle_safety(
    vehicle: Any,
    *,
    stale_after_s: float,
    disconnect_grace_s: float = 0.0,
    allow_blocked: bool = False,
) -> tuple[bool, str]:
    if vehicle is None:
        return False, "SEER STATE 연결 없음"
    if not bool(getattr(vehicle, "_running", True)):
        return False, "SEER client stopped"
    connected = bool(getattr(vehicle, "is_connected", lambda: False)())
    age_fn = getattr(vehicle, "seconds_since_last_rx", None)
    state_age_s: float | None = None
    if callable(age_fn):
        try:
            state_age_s = float(age_fn())
        except Exception:
            state_age_s = None
    if not connected:
        # A STATE socket can spend a few hundred milliseconds reopening after a
        # Wi-Fi hiccup even though the most recent state is still fresh.  Do not
        # convert that short reconnect into a full docking hard-stop/recovery
        # cycle.  API2010 still has a finite dead-man duration, and cached
        # emergency/blocked flags below remain authoritative during this tiny
        # bridge.  A real outage beyond the grace stays fail-closed.
        if not (
            disconnect_grace_s > 0.0
            and state_age_s is not None
            and math.isfinite(state_age_s)
            and state_age_s <= float(disconnect_grace_s)
        ):
            return False, "SEER STATE 연결 없음"
    try:
        if (
            (state_age_s is not None and state_age_s > float(stale_after_s))
            or bool(vehicle.is_rx_stale(stale_after_s))
        ):
            return False, f"SEER STATE stale > {stale_after_s:.1f}s"
    except Exception:
        return False, "SEER STATE freshness 확인 실패"
    if bool(getattr(vehicle, "_emergency", False)) or bool(getattr(vehicle, "_physical_emergency", False)) or bool(getattr(vehicle, "_driver_emergency", False)):
        return False, "SEER emergency"
    if bool(getattr(vehicle, "_blocked", False)) and not bool(allow_blocked):
        return False, "SEER blocked"
    motor_enabled, motor_source, _electric = _motor_status_snapshot(vehicle)
    # ``electric`` from combined STATUS 1100 is firmware-dependent and is not
    # authoritative enough to prevent even a zero-velocity CONTROL probe.
    # We never auto-enable the motors here.  If motion is genuinely disabled,
    # the SEER controller rejects API 2010 and the existing ret_code/exception
    # path stops docking safely.  Explicit motor_* signals still fail closed.
    if not motor_enabled and motor_source != "electric":
        return False, "SEER motor disabled"
    return True, "safe" if connected else "safe (STATE reconnect grace)"


async def _safe_stop(vehicle: Any, *, timeout_s: Optional[float] = None,
                     verify_response: bool = False) -> str:
    """도킹의 open-loop 속도만 빠르게 정지하고 TASK 상태는 건드리지 않는다."""

    if vehicle is None:
        return "vehicle unavailable"

    # 2026-08-27 실물 로그에서 blocked 순간마다 공용 control.stop()이
    # API 2000 뒤에 TASK_CANCEL(3003)까지 호출하면서 약 2~3초의 응답 지연이
    # 생겼다. 도킹은 Path Nav가 아니라 API 2010 dead-man 속도 제어이므로
    # 여기서는 CONTROL 포트의 정지 명령만 사용해야 다음 zero-probe 복구가
    # 같은 포트에서 결정론적으로 이어진다.
    stop_timeout_s = max(0.25, min(0.80, float(getattr(vehicle, "command_timeout", 3.0))))
    if timeout_s is not None:
        stop_timeout_s = max(0.25, float(timeout_s))
    try:
        sender = getattr(vehicle, "send_command", None)
        if callable(sender):
            response = await asyncio.wait_for(sender("stop", timeout=stop_timeout_s), timeout=stop_timeout_s + 0.15)
        else:
            # 테스트 더블/구버전 호환용이다. 실물 SeerClient는 위 경로를 탄다.
            response = await asyncio.wait_for(vehicle.control.stop(), timeout=stop_timeout_s + 0.15)
        if verify_response and (not isinstance(response, Mapping)
                or type(response.get("ret_code")) not in (int, float)
                or response.get("ret_code") != 0):
            raise RuntimeError(f"stop rejected: {response!r}")
        vehicle._vx = 0.0
        vehicle._vy = 0.0
        vehicle._w = 0.0
        return "API 2000 open-loop stop confirmed"
    except Exception as first:
        try:
            zero_kwargs = dict(vx_mps=0.0, vy_mps=0.0, w_rad_s=0.0, duration_ms=100)
            if timeout_s is not None:
                zero_kwargs["timeout"] = stop_timeout_s
            response = await asyncio.wait_for(
                vehicle.control.drive_native(**zero_kwargs),
                timeout=stop_timeout_s + 0.15,
            )
            if verify_response and (not isinstance(response, Mapping)
                    or type(response.get("ret_code")) not in (int, float)
                    or response.get("ret_code") != 0):
                raise RuntimeError(f"zero fallback rejected: {response!r}")
            vehicle._vx = 0.0
            vehicle._vy = 0.0
            vehicle._w = 0.0
            return f"API 2010 zero fallback confirmed after stop error: {first}"
        except Exception as second:
            return f"stop transport failed: {type(first).__name__}: {first}; zero fallback: {type(second).__name__}: {second}"


def _abort_docking_control_transport(vehicle: Any) -> bool:
    """Abort only the existing CONTROL TCP transport without blocking the camera loop.

    ``asyncio.wait_for(vehicle.control.drive_native(...))`` used to cancel the
    request on the camera/control coroutine itself.  On the real controller the
    cancellation then waited for ``StreamWriter.wait_closed()``/reconnect and
    produced the repeated ~1.4-1.6 s camera + command freezes seen in the 83.5 s
    run.  Docking now owns the timeout policy: it aborts the CONTROL stream
    immediately, lets the outstanding request unwind in a background task, and
    keeps RealSense/AprilTag/LiDAR processing alive.  The next CONTROL request
    reconnects through the normal SeerPortConnection path.
    """

    try:
        conn = getattr(vehicle, "_ports", {}).get(ApiPort.CONTROL)
        writer = getattr(conn, "writer", None)
        if conn is None or writer is None:
            return False

        # Detach the logical CONTROL connection *before* cancelling the
        # outstanding request.  SeerPortConnection.request() handles
        # CancelledError by awaiting disconnect(); if ``self.writer`` still
        # points at the aborted StreamWriter that wait_closed() can take
        # seconds on a degraded Wi-Fi link.  During that time docking sees the
        # request as still in-flight and cannot start the reconnecting API2010
        # command.  Detaching makes that cancellation cleanup O(1); the next
        # request reconnects this logical CONTROL port through its normal
        # preflight path.  STATE/camera/WebUI channels are untouched.
        try:
            conn.writer = None
            conn.reader = None
            conn._running = False
        except Exception:
            pass

        transport = getattr(writer, "transport", None)
        if transport is None:
            transport = getattr(writer, "_transport", None)
        if transport is not None and hasattr(transport, "abort"):
            transport.abort()
            return True
        writer.close()
        return True
    except Exception:
        return False


async def _zero_control_probe(vehicle: Any, *, timeout_s: float = 0.9) -> tuple[bool, str, Any]:
    """blocked 해제 뒤 비영속 zero 명령으로 CONTROL 연결만 안전하게 확인한다."""

    try:
        response = await asyncio.wait_for(
            vehicle.control.drive_native(
                vx_mps=0.0, vy_mps=0.0, w_rad_s=0.0, duration_ms=100
            ),
            timeout=max(0.25, float(timeout_s)),
        )
        return True, "CONTROL zero probe accepted", response
    except Exception as exc:
        return False, f"CONTROL zero probe {type(exc).__name__}: {exc}", None


def _camera_display_metrics(
    detection: Optional[TagDetection],
    depth_m: np.ndarray | None,
    *,
    source: Any,
    t_base_camera: np.ndarray,
    t_marker_dock: np.ndarray,
    cfg: Mapping[str, Any],
    depth_cfg: Mapping[str, Any],
    rgbd_pose: RgbdWallPose | None = None,
) -> dict[str, Any]:
    """Return the exact tracker values shown in the RGB overlay and WebUI table.

    Primary pose selection is intentionally confidence ordered:

    1. RGB-D wall-plane pose, when a robust plane can be fitted around the
       wall-mounted tag.  This uses a much wider physical baseline than the
       40-mm square itself and avoids planar-PnP yaw blow-up at long range.
    2. IPPE/PnP marker-centre normal geometry as a fallback.

    The PnP values are retained in separate diagnostic fields so the operator
    can see when the small-square solution disagrees with the RGB-D wall pose.
    These are display measurements, not motion-validity decisions.
    """

    metrics: dict[str, Any] = {
        "axis_distance_m": None,
        "axis_error_m": None,
        "yaw_error_deg": None,
        "du_error_px": None,
        "tag_depth_m": None,
        "tag_depth_source": "-",
        "marker_pitch_error_deg": None,
        "marker_pitch_deg": None,
        "marker_pitch_raw_deg": None,
        "marker_side_px": None,
        "reprojection_error_px": None,
        "marker_pnp_pose_source": "",
        "marker_pnp_pre_recovery_error_px": None,
        "display_target_du_px": None,
        "display_du_px": None,
        "display_target_pitch_deg": None,
        "display_bearing_x_deg": None,
        "display_bearing_y_deg": None,
        "display_estimated_tag_size_m": None,
        "pose_measurement_source": "-",
        "pose_measurement_confidence": None,
        "wall_plane_rms_mm": None,
        "wall_plane_inlier_ratio": None,
        "wall_plane_inliers": None,
        "wall_plane_span_m": None,
        "pose_position_sigma_m": None,
        "pose_yaw_sigma_deg": None,
        "pnp_axis_distance_m": None,
        "pnp_axis_error_m": None,
        "pnp_yaw_error_deg": None,
    }
    if detection is None:
        return metrics

    cx = float(source.camera_matrix[0, 2])
    cy = float(source.camera_matrix[1, 2])
    center = np.asarray(detection.corners_px, dtype=float).mean(axis=0)
    du = float(center[0] - cx)
    dv = float(center[1] - cy)
    metrics["display_du_px"] = du
    metrics["display_bearing_x_deg"] = math.degrees(
        math.atan2(du, float(source.camera_matrix[0, 0]))
    )
    metrics["display_bearing_y_deg"] = math.degrees(
        math.atan2(dv, float(source.camera_matrix[1, 1]))
    )
    metrics["marker_side_px"] = float(detection.marker_side_px)
    metrics["reprojection_error_px"] = float(detection.reprojection_error_px)
    metrics["marker_pnp_pose_source"] = getattr(detection, "pose_source", "")
    metrics["marker_pnp_pre_recovery_error_px"] = getattr(detection, "pre_recovery_reprojection_error_px", None)
    metrics["marker_pitch_raw_deg"] = float(detection.marker_pitch_raw_deg)
    if detection.angle_reliable:
        metrics["marker_pitch_deg"] = float(detection.marker_pitch_deg)

    # Always keep the direct PnP result for diagnostics/fallback.  Translation
    # from PnP is usually useful even when the tiny planar target's normal is
    # not trustworthy enough for yaw control.
    pnp_axis: tuple[float, float, float] | None = None
    try:
        pnp_axis = base_pose_from_marker_center_axis(
            t_base_camera,
            detection.t_camera_marker,
        )
        metrics["pnp_axis_distance_m"] = float(pnp_axis[0])
        metrics["pnp_axis_error_m"] = float(pnp_axis[1])
        metrics["pnp_yaw_error_deg"] = math.degrees(float(pnp_axis[2]))
    except (ValueError, FloatingPointError):
        pnp_axis = None

    if rgbd_pose is not None:
        axis_x = float(rgbd_pose.x_m)
        axis_y = float(rgbd_pose.y_m)
        axis_yaw = float(rgbd_pose.yaw_rad)
        metrics["pose_measurement_source"] = "RGBD_WALL_PLANE"
        metrics["pose_measurement_confidence"] = float(rgbd_pose.confidence)
        metrics["wall_plane_rms_mm"] = 1000.0 * float(rgbd_pose.plane_rms_m)
        metrics["wall_plane_inlier_ratio"] = float(rgbd_pose.inlier_ratio)
        metrics["wall_plane_inliers"] = int(rgbd_pose.inlier_count)
        metrics["wall_plane_span_m"] = float(rgbd_pose.horizontal_span_m)
        metrics["pose_position_sigma_m"] = float(rgbd_pose.position_sigma_m)
        metrics["pose_yaw_sigma_deg"] = math.degrees(float(rgbd_pose.yaw_sigma_rad))
    elif pnp_axis is not None:
        axis_x, axis_y, axis_yaw = pnp_axis
        metrics["pose_measurement_source"] = "PNP_FALLBACK"
        # Pixel footprint is a useful intuitive confidence proxy for the small
        # planar target.  Do not overstate precision at long range.
        side = max(1.0, float(detection.marker_side_px))
        metrics["pose_measurement_confidence"] = float(np.clip(side / 80.0, 0.10, 0.85))
        metrics["pose_yaw_sigma_deg"] = float(np.clip(90.0 / side, 0.35, 6.0))
        metrics["pose_position_sigma_m"] = max(0.003, 0.003 * float(detection.t_camera_marker[2, 3]))
    else:
        axis_x = axis_y = axis_yaw = None

    if axis_x is not None:
        metrics["axis_distance_m"] = float(axis_x)
        metrics["axis_error_m"] = float(axis_y)
        metrics["yaw_error_deg"] = math.degrees(float(axis_yaw))
        try:
            target = visual_target_for_base_distance(
                t_base_camera,
                t_marker_dock,
                source.camera_matrix,
                float(axis_x),
            )
            metrics["display_target_du_px"] = float(target.du_px)
            metrics["du_error_px"] = du - float(target.du_px)
            target_pitch_deg = math.degrees(float(target.pitch_rad))
            metrics["display_target_pitch_deg"] = target_pitch_deg
            if detection.angle_reliable:
                pitch_error = (
                    (float(detection.marker_pitch_deg) - target_pitch_deg + 180.0) % 360.0
                ) - 180.0
                metrics["marker_pitch_error_deg"] = pitch_error
        except (ValueError, FloatingPointError):
            metrics["display_target_du_px"] = 0.0
            metrics["du_error_px"] = du
            metrics["display_target_pitch_deg"] = 0.0
            if detection.angle_reliable:
                metrics["marker_pitch_error_deg"] = float(detection.marker_pitch_deg)
    else:
        # DU and depth are still useful when a pose cannot be formed.
        metrics["display_target_du_px"] = 0.0
        metrics["du_error_px"] = du

    # For display, keep the value alive at close range.  Motion safety still uses
    # _validate_depth() with the stricter configured minimum/tolerance.  The
    # RGB-D plane intersection is the preferred tag-centre depth because it is
    # spatially consistent with the pose being shown.
    if rgbd_pose is not None:
        metrics["tag_depth_m"] = float(rgbd_pose.tag_center_camera_m[2])
        metrics["tag_depth_source"] = "rgbd-plane"
    else:
        display_min_valid_m = max(0.01, float(depth_cfg.get("display_min_valid_m", 0.05)))
        metric_depth = median_depth_at_pixel(
            depth_m,
            center,
            radius_px=int(depth_cfg.get("tag_patch_radius_px", 6)),
            min_valid_m=display_min_valid_m,
            max_valid_m=float(depth_cfg.get("max_valid_m", 6.0)),
        )
        pnp_depth = float(detection.t_camera_marker[2, 3])
        if metric_depth is not None:
            metrics["tag_depth_m"] = float(metric_depth)
            metrics["tag_depth_source"] = "depth"
            if pnp_depth > 1e-6:
                metrics["display_estimated_tag_size_m"] = (
                    float(cfg["tag_size_m"]) * float(metric_depth) / pnp_depth
                )
        elif math.isfinite(pnp_depth) and pnp_depth > 0.0:
            metrics["tag_depth_m"] = pnp_depth
            metrics["tag_depth_source"] = "pnp-fallback"
    return metrics


def _mode3_camera_only_pose(dock_mode: str, marker_target_mode: str) -> bool:
    """Modes 2 and 3 share the fresh-PnP alignment pose with guided marker modes.

    IMU heading, SEER hardware protection and camera lost-tag stops remain
    independent of this optical pose source selection.
    """
    return dock_mode == "marker" and marker_target_mode in (
        "marker", "marker_charge_creep", "marker_pin_insert", "marker_two_stage",
        "marker_two_stage_final", "marker_reapproach",
    )


def _motion_reprojection_limit(cfg: dict, dock_mode: str, marker_target_mode: str) -> float:
    """Use one PnP quality ceiling at every mode-3 motion acceptance gate."""
    strict = float(cfg.get("max_reprojection_error_px", 2.0))
    return max(strict, 3.0) if _mode3_camera_only_pose(dock_mode, marker_target_mode) else strict


def _application_depth_roi_clearance(raw_clearance_m: float, dock_mode: str) -> float:
    """Disable ONLY this Python RealSense depth ROI motion-stop in marker mode.

    The depth image and measured clearance remain available for visual
    diagnostics. SEER controller-side BLOCKED / e-stop / motor/communication
    checks and lost-tag stops are unaffected. Classic keeps the original gate.
    """
    return math.inf if dock_mode == "marker" else raw_clearance_m


def _draw_legacy_camera_preview(
    frame: np.ndarray,
    depth_m: np.ndarray | None,
    *,
    source: Any,
    detector: SquareMarkerPoseDetector,
    detection: Optional[TagDetection],
    t_base_camera: np.ndarray,
    t_marker_dock: np.ndarray,
    cfg: Mapping[str, Any],
    depth_cfg: Mapping[str, Any],
    clearance_m: float,
    control_valid: bool,
    control_note: str,
    display_metrics: Mapping[str, Any] | None = None,
    taught_marker_target: Mapping[str, Any] | None = None,
    marker_measurement: Mapping[str, float] | None = None,
    marker_gate: Mapping[str, Any] | None = None,
) -> tuple[np.ndarray, dict[str, Any]]:
    """Render low-latency RGB + depth using the same values as the status table."""

    import cv2

    metrics = dict(
        display_metrics
        if display_metrics is not None
        else _camera_display_metrics(
            detection,
            depth_m,
            source=source,
            t_base_camera=t_base_camera,
            t_marker_dock=t_marker_dock,
            cfg=cfg,
            depth_cfg=depth_cfg,
        )
    )

    # Keep detection at the full 1280x720 source resolution, but render the web
    # preview from a smaller RGB panel before depth colormap/JPEG encoding.  This
    # removes a large amount of CPU work without changing the docking math.
    camera_cfg = cfg.get("camera", {}) if isinstance(cfg.get("camera", {}), Mapping) else {}
    src_h, src_w = frame.shape[:2]
    target_w = max(320, min(src_w, int(camera_cfg.get("preview_rgb_width_px", 800))))
    target_h_limit = max(180, int(camera_cfg.get("preview_rgb_height_px", 450)))
    scale = min(1.0, target_w / max(1, src_w), target_h_limit / max(1, src_h))
    out_w = max(1, int(round(src_w * scale)))
    out_h = max(1, int(round(src_h * scale)))
    if out_w != src_w or out_h != src_h:
        color = cv2.resize(frame, (out_w, out_h), interpolation=cv2.INTER_AREA)
    else:
        color = frame.copy()
    sx = out_w / float(src_w)
    sy = out_h / float(src_h)

    cx_full = float(source.camera_matrix[0, 2])
    cy_full = float(source.camera_matrix[1, 2])
    cx = int(round(cx_full * sx))
    cy = int(round(cy_full * sy))
    cv2.drawMarker(color, (cx, cy), (255, 255, 0), cv2.MARKER_CROSS, 22, 2)

    goal_center = None
    # Purple = saved target, green = detected marker. Pixel contours are
    # guidance overlays, not the precision controller's measurement source.
    target = taught_marker_target
    if target is not None:
        try:
            corners_saved = target.get("corners_px")
            taught_w = int(target.get("frame_width_px", 0))
            taught_h = int(target.get("frame_height_px", 0))
            if (corners_saved is not None and taught_w == src_w and taught_h == src_h):
                corners_goal = np.asarray(corners_saved, dtype=float).reshape(4,2)
            else:
                # Approximate visual-only square for older PnP references;
                # the saved optical X/Y/Z still projects the actual goal center.
                z_goal = float(target["z_m"])
                if z_goal <= 0.0:
                    raise ValueError("invalid goal depth")
                k = source.camera_matrix
                gx = float(k[0,0])*float(target["x_m"])/z_goal + float(k[0,2])
                gy = float(k[1,1])*float(target["y_m"])/z_goal + float(k[1,2])
                half = float(k[0,0])*float(target.get("tag_size_m",cfg.get("tag_size_m",0.04)))/(2*z_goal)
                corners_goal = np.array([[gx-half,gy-half],[gx+half,gy-half],
                                         [gx+half,gy+half],[gx-half,gy+half]])
            corners_goal[:,0] *= sx
            corners_goal[:,1] *= sy
            goal_i = np.round(corners_goal).astype(np.int32)
            cv2.polylines(color,[goal_i],True,(255,80,255),2,cv2.LINE_AA)
            for g in goal_i:
                cv2.circle(color,(int(g[0]),int(g[1])),3,(255,80,255),-1)
            goal_center=tuple(np.round(np.mean(corners_goal,axis=0)).astype(int))
            cv2.drawMarker(color,goal_center,(255,80,255),cv2.MARKER_TILTED_CROSS,20,2)
            cv2.putText(color,"SAVED TARGET",(max(3,goal_center[0]-55),min(out_h-8,max(60,goal_center[1]-13))),cv2.FONT_HERSHEY_SIMPLEX,0.43,(255,80,255),1,cv2.LINE_AA)
        except (ValueError, TypeError, KeyError, IndexError, OverflowError):
            pass

    if detection is not None:
        center_full = np.asarray(detection.corners_px, dtype=float).mean(axis=0)
        center = (int(round(center_full[0] * sx)), int(round(center_full[1] * sy)))
        corners = np.asarray(detection.corners_px, dtype=float).copy()
        corners[:, 0] *= sx
        corners[:, 1] *= sy
        corners_i = np.round(corners).astype(np.int32)
        cv2.polylines(color, [corners_i], True, (0, 255, 0), 2)
        cv2.circle(color, center, 4, (0, 0, 255), -1)
        # Marker-mode visual error is goal-marker centre -> current marker centre,
        # never camera optical centre -> current marker.  Classic mode retains
        # the original camera-centre reference when no stored target exists.
        line_origin = goal_center if goal_center is not None else (cx, cy)
        cv2.line(color, line_origin, center, (0, 0, 255), 2, cv2.LINE_AA)

    # Keep the live camera HUD intentionally minimal.  Operators only need the
    # two steering references during docking: optical-camera error and AMR
    # rotation-centre error.  Detailed sensor/PnP/RGB-D diagnostics remain in
    # the folded WebUI diagnostics section instead of covering the image.
    camera_du_px = metrics.get("display_du_px")
    camera_angle_deg = metrics.get("marker_pitch_error_deg")
    axis_x = metrics.get("axis_distance_m")
    axis_y = metrics.get("axis_error_m")
    axis_angle_deg = metrics.get("yaw_error_deg")
    tag_depth_m = metrics.get("tag_depth_m")
    camera_du_mm = None
    rotation_center_du_px = None
    rotation_center_du_mm = None
    try:
        fx_px = float(source.camera_matrix[0, 0])
        if (
            camera_du_px is not None
            and tag_depth_m is not None
            and abs(fx_px) > 1e-6
        ):
            camera_du_mm = 1000.0 * float(tag_depth_m) * float(camera_du_px) / fx_px
        if axis_x is not None and axis_y is not None and abs(float(axis_x)) > 1e-6:
            rotation_center_du_px = fx_px * float(axis_y) / float(axis_x)
        if axis_y is not None:
            rotation_center_du_mm = 1000.0 * float(axis_y)
    except (TypeError, ValueError, FloatingPointError):
        camera_du_mm = None
        rotation_center_du_px = None
        rotation_center_du_mm = None

    def _hud_value(value: Any, *, digits: int, suffix: str) -> str:
        try:
            number = float(value)
        except (TypeError, ValueError):
            return "-"
        if not math.isfinite(number):
            return "-"
        return f"{number:+.{digits}f}{suffix}"

    hud_lines = [
        (
            "CAMERA  |  DU="
            + _hud_value(camera_du_px, digits=1, suffix=" px")
            + " / "
            + _hud_value(camera_du_mm, digits=1, suffix=" mm")
            + "  |  ANGLE="
            + _hud_value(camera_angle_deg, digits=2, suffix=" deg")
            + "  |  MARKER DIST="
            + _hud_value(tag_depth_m, digits=3, suffix=" m"),
            (80, 255, 80) if detection is not None else (160, 160, 160),
        ),
        (
            "ROTATION CENTER  |  DU="
            + _hud_value(rotation_center_du_px, digits=1, suffix=" px")
            + " / "
            + _hud_value(rotation_center_du_mm, digits=1, suffix=" mm")
            + "  |  ANGLE="
            + _hud_value(axis_angle_deg, digits=2, suffix=" deg")
            + "  |  MARKER DIST="
            + _hud_value(axis_x, digits=3, suffix=" m"),
            (255, 255, 255) if detection is not None else (160, 160, 160),
        ),
    ]

    if target is not None:
        goal_txt = ("SAVED PNP X="+_hud_value(float(target["x_m"])*1000.0,digits=2,suffix="mm")
                    + " Z="+_hud_value(float(target["z_m"])*1000.0,digits=2,suffix="mm")
                    + " YAW="+_hud_value(target["yaw_deg"],digits=2,suffix="deg"))
        hud_lines.append((goal_txt,(255,80,255)))
        if marker_measurement is not None:
            current_txt = (("HOLD  PNP X=" if marker_measurement.get("display_held") else "LIVE  PNP X=")+_hud_value(float(marker_measurement["x_m"])*1000.0,digits=2,suffix="mm")
                           + " Z="+_hud_value(float(marker_measurement["z_m"])*1000.0,digits=2,suffix="mm")
                           + " YAW="+_hud_value(marker_measurement["yaw_deg"],digits=2,suffix="deg"))
            hud_lines.append((current_txt,(80,255,80)))
        gate = marker_gate or {}
        diff_txt=("DELTA X="+_hud_value(gate.get("dx_mm"),digits=2,suffix="mm")
                  + " Z="+_hud_value(gate.get("dz_mm"),digits=2,suffix="mm")
                  + " YAW="+_hud_value(gate.get("dyaw_deg"),digits=2,suffix="deg")
                  + " ["+("WITHIN TOL" if gate.get("ok") else "NOT ALIGNED")+"]")
        hud_lines.append((diff_txt,(80,255,80) if gate.get("ok") else (0,210,255)))

    line_height = 18
    panel_height = min(color.shape[0] - 2, 10 + line_height * len(hud_lines))
    panel = color.copy()
    cv2.rectangle(panel, (2, 2), (color.shape[1] - 3, panel_height), (10, 10, 10), -1)
    cv2.addWeighted(panel, 0.82, color, 0.18, 0.0, color)
    for index, (text, text_color) in enumerate(hud_lines):
        cv2.putText(
            color,
            text,
            (9, 16 + index * line_height),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.40,
            text_color,
            1,
            cv2.LINE_AA,
        )

    preview = color
    if bool(getattr(source, "has_depth", False)) and depth_m is not None:
        if depth_m.shape[:2] != (out_h, out_w):
            depth_small = cv2.resize(depth_m, (out_w, out_h), interpolation=cv2.INTER_NEAREST)
        else:
            depth_small = depth_m
        depth = depth_colormap(depth_small, float(depth_cfg.get("preview_max_m", 4.0)))
        preview = np.hstack([color, depth])
    return preview, metrics

def _render_and_write_preview(
    preview_path: Path,
    frame: np.ndarray,
    depth_m: np.ndarray | None,
    *,
    source: Any,
    detector: SquareMarkerPoseDetector,
    detection: Optional[TagDetection],
    t_base_camera: np.ndarray,
    t_marker_dock: np.ndarray,
    cfg: Mapping[str, Any],
    depth_cfg: Mapping[str, Any],
    clearance_m: float,
    control_valid: bool,
    control_note: str,
    jpeg_quality: int,
    display_metrics: Mapping[str, Any] | None = None,
    taught_marker_target: Mapping[str, Any] | None = None,
    marker_measurement: Mapping[str, float] | None = None,
    marker_gate: Mapping[str, Any] | None = None,
    telemetry_path: Path | None = None,
    telemetry: Mapping[str, Any] | None = None,
    recorder: DockingSessionRecorder | None = None,
) -> dict[str, Any]:
    """Render + JPEG encode + publish entirely off the docking control loop."""

    started = time.monotonic()
    preview, rendered_metrics = _draw_legacy_camera_preview(
        frame,
        depth_m,
        source=source,
        detector=detector,
        detection=detection,
        t_base_camera=t_base_camera,
        t_marker_dock=t_marker_dock,
        cfg=cfg,
        depth_cfg=depth_cfg,
        clearance_m=clearance_m,
        control_valid=control_valid,
        control_note=control_note,
        display_metrics=display_metrics,
        taught_marker_target=taught_marker_target,
        marker_measurement=marker_measurement,
        marker_gate=marker_gate,
    )
    _write_preview(preview_path, preview, jpeg_quality=jpeg_quality)
    completed_wall = time.time()
    frame_status = dict(telemetry or {})
    # The image HUD, recorder and browser telemetry all use the exact same
    # tracker snapshot.  This keeps replay, live table and camera overlay aligned.
    frame_status.update(rendered_metrics)
    frame_status["frame_updated_at"] = completed_wall
    frame_status["updated_at"] = completed_wall
    if recorder is not None:
        recorder.submit_frame(preview, frame_status)
    if telemetry_path is not None and telemetry is not None:
        try:
            atomic_write_json(Path(telemetry_path), frame_status, timeout_s=0.20)
        except (OSError, TimeoutError):
            # The image has already been published.  A later frame gets another
            # chance to publish telemetry, so never stall the detector/control
            # loop on this debug/UI sidecar.
            pass
    ended = time.monotonic()
    return {
        "duration_ms": 1000.0 * (ended - started),
        "completed_monotonic": ended,
        "completed_wall": completed_wall,
    }


def _control_port_health(vehicle: Any) -> dict[str, Any]:
    """Return a local-only snapshot of the existing SeerClient CONTROL port."""

    getter = getattr(vehicle, "connection_health", None)
    if not callable(getter):
        return {}
    try:
        health = getter()
    except Exception as exc:
        return {"connected": False, "last_error": f"{type(exc).__name__}: {exc}"}
    ports = health.get("ports", {}) if isinstance(health, Mapping) else {}
    control = ports.get("CONTROL", {}) if isinstance(ports, Mapping) else {}
    return dict(control) if isinstance(control, Mapping) else {}


async def _refresh_live_state(vehicle: Any) -> str:
    """LIVE 안전 판정 직전에 STATE 캐시를 한 번 최신화한다.

    카메라 준비나 PREVIEW→LIVE 전환이 길어지면 기존 캐시가 1~2초 이상 오래될 수 있다.
    LIVE 시작 직전에는 같은 SeerClient의 직렬화된 STATE 요청을 한 번 수행해 stale 캐시 때문에
    실제로 안전한 장비를 시작 단계에서 거부하지 않도록 한다.
    """

    poll_once = getattr(vehicle, "_poll_once", None)
    if not callable(poll_once):
        service = getattr(vehicle, "status_service", None)
        poll_once = getattr(service, "poll_once", None)
    if not callable(poll_once):
        return "STATE refresh unavailable"
    try:
        await poll_once()
        return "STATE refreshed"
    except Exception as exc:
        return f"STATE refresh failed: {type(exc).__name__}: {exc}"


async def _live_control_preflight(
    vehicle: Any,
    cfg: Mapping[str, Any],
    publish: Any,
) -> tuple[Any, dict[str, Any], str]:
    """Verify live motion without treating a recoverable CONTROL socket as fatal.

    SEER logical ports reconnect independently.  A CONTROL socket can be down
    while STATE is healthy, and ``drive_native`` already reconnects that port
    *before* sending a request.  The old live preflight inspected the local
    health snapshot first and failed immediately, which prevented that safe
    reconnect path from ever running.

    A zero-velocity API-2010 request is the authoritative live-motion probe.
    It is retried only when no non-zero motion has been requested.  Emergency,
    blocked and motor-disabled states are never bypassed.
    """

    seer_cfg = dict(cfg.get("seer", {})) if isinstance(cfg.get("seer", {}), Mapping) else {}
    retries = max(1, min(10, int(seer_cfg.get("preflight_retries", 3))))
    retry_delay_s = max(0.0, min(2.0, float(seer_cfg.get("preflight_retry_delay_s", 0.25))))
    stale_after_s = max(0.2, float(seer_cfg.get("status_timeout_s", seer_cfg.get("state_timeout_s", 1.5))))

    model = str(getattr(vehicle, "_robot_model", "") or "")
    expected_model = str(seer_cfg.get("expected_model_contains", "SBA-400EU") or "").strip()
    if bool(seer_cfg.get("strict_model_match", False)) and expected_model and expected_model not in model:
        raise RuntimeError(
            f"LIVE preflight refused: unexpected robot model {model or '-'}; "
            f"expected contains {expected_model}"
        )

    mode = str(getattr(vehicle, "_mode", "") or "").strip()
    mode_warning = ""
    if bool(seer_cfg.get("require_manual_mode", False)) and mode and "manual" not in mode.lower():
        # Firmware revisions differ in the text/value exposed for operation
        # mode.  Do not reject solely from that cached label.  The correlated
        # zero-velocity API-2010 response below is the real authority on whether
        # the controller currently accepts open-loop motion.
        mode_warning = f"configured manual mode preferred; reported mode={mode}"

    last_detail = "preflight not attempted"
    last_health: dict[str, Any] = {}
    for attempt in range(1, retries + 1):
        state_refresh = await _refresh_live_state(vehicle)
        safe, reason = _vehicle_safety(vehicle, stale_after_s=stale_after_s)
        motor_enabled, motor_source, electric_state = _motor_status_snapshot(vehicle)
        motor_warning = (
            "STATUS 1100 electric=false is advisory; CONTROL API 2010 will decide motion acceptance"
            if (not motor_enabled and motor_source == "electric")
            else ""
        )
        last_health = _control_port_health(vehicle)
        publish(
            "starting",
            "LIVE_PREFLIGHT",
            f"SEER live-motion preflight {attempt}/{retries}: {reason}",
            state_refresh=state_refresh,
            preflight_attempt=attempt,
            preflight_retries=retries,
            seer_mode=mode or "-",
            seer_mode_warning=mode_warning,
            motor_enabled=motor_enabled,
            motor_flag_source=motor_source,
            electric_state=electric_state,
            motor_warning=motor_warning,
            control_connected=last_health.get("connected"),
            control_reconnect_count=last_health.get("reconnect_count"),
            control_last_error=last_health.get("last_error", ""),
        )
        if not safe:
            last_detail = reason
            # These are real safety interlocks, not transport races.  Waiting
            # and silently retrying them could surprise the operator.
            if reason in {"SEER emergency", "SEER blocked", "SEER motor disabled"}:
                break
        else:
            try:
                response = await vehicle.control.drive_native(
                    vx_mps=0.0, vy_mps=0.0, w_rad_s=0.0, duration_ms=100
                )
                last_health = _control_port_health(vehicle)
                publish(
                    "starting",
                    "LIVE_READY",
                    "SEER CONTROL zero-velocity probe accepted; waiting for first camera frame",
                    preflight_attempt=attempt,
                    preflight_retries=retries,
                    seer_mode=mode or "-",
                    seer_mode_warning=mode_warning,
                    motor_enabled=motor_enabled,
                    motor_flag_source=motor_source,
                    electric_state=electric_state,
                    motor_warning=motor_warning,
                    control_probe_response=response,
                    control_connected=last_health.get("connected"),
                    control_reconnect_count=last_health.get("reconnect_count"),
                    control_last_error=last_health.get("last_error", ""),
                )
                return response, last_health, mode_warning
            except Exception as exc:
                last_detail = f"API 2010 zero probe: {type(exc).__name__}: {exc}"
                last_health = _control_port_health(vehicle)

        if attempt < retries:
            await asyncio.sleep(retry_delay_s)

    health_detail = str(last_health.get("last_error", "") or "").strip()
    suffix = f"; CONTROL={health_detail}" if health_detail else ""
    mode_suffix = f"; mode={mode}" if mode else ""
    raise RuntimeError(
        f"LIVE preflight refused after {retries} attempt(s): {last_detail}{suffix}{mode_suffix}"
    )


@motor_motion_action
async def run_camera_docking(
    vehicle: Any,
    *,
    live: bool,
    action_id: str = "",
    max_runtime_s: Optional[float] = None,
    config_path: Optional[Path] = None,
    manual_stage: Optional[str] = None,
    dock_mode: str = "classic",
    marker_target_mode: str = "marker",
    postdock_monitor: bool = False,
    two_stage_plan: Optional[Mapping[str, Any]] = None,
    two_stage_guard: Any = None,
    reapproach_plan: Optional[Mapping[str, Any]] = None,
    reapproach_probe: bool = False,
    preview_selection_revision: Optional[str] = None,
) -> DockingRunResult:
    """Run the AprilTag docking loop while reusing an existing SeerClient."""

    dock_mode = str(dock_mode or "classic").strip().lower()
    if dock_mode not in {"classic", "marker"}:
        raise ValueError("dock_mode must be classic or marker")
    if dock_mode == "marker" and not live and not postdock_monitor:
        raise ValueError("marker dock_mode requires LIVE")
    if postdock_monitor and (live or dock_mode != "marker" or marker_target_mode not in ("marker_charge_creep", "marker_pin_insert", "marker_two_stage", "marker_two_stage_final", "marker_reapproach")):
        raise ValueError("postdock_monitor is a non-driving mode-3 camera observer only")
    marker_target_mode = str(marker_target_mode or "marker").strip().lower()
    if marker_target_mode not in {"marker", "marker_charge_creep", "marker_pin_insert", "marker_two_stage", "marker_two_stage_final", "marker_reapproach"}:
        raise ValueError("invalid marker_target_mode")
    if live and dock_mode == "marker" and marker_target_mode in ("marker_charge_creep", "marker_pin_insert", "marker_two_stage", "marker_two_stage_final", "marker_reapproach") and not action_id:
        raise ValueError("marker_charge_creep requires an owning dock_charge action")
    # Another action must not cancel the observer driving an active contact
    # insertion. The owning dock_charge calls this runner with its own ID.
    dock_status = getattr(vehicle, "_dock_charge_status", None)
    if (not postdock_monitor and bool(getattr(vehicle, "_dock_charge_in_progress", False))
            and isinstance(dock_status, Mapping)
            and str(dock_status.get("action_id", "") or "") != str(action_id or "")):
        raise CameraBusyError("CAMERA_BUSY: another dock_charge action owns the camera observer")
    motor_recovery_epoch = int(getattr(vehicle, '_motor_recovery_epoch', 0))
    if live and bool(getattr(getattr(vehicle, 'motor_recovery', None), 'active', False)):
        raise RuntimeError('MOTOR_RECOVERY_HOLD: 모터 복구 중 새 카메라 도킹 금지')
    # A prior successful charge may still own the passive camera preview. Wait
    # for its real source/lease cleanup before opening any new camera action.
    if live and not postdock_monitor:
        from .marker_charge_observer import stop_mode3_dz_observer
        await stop_mode3_dz_observer(vehicle)
    config_path = Path(config_path or default_config_path())
    base_cfg = json.loads(config_path.read_text(encoding="utf-8"))
    status_path, preview_path = _runtime_paths()
    robot_ip = str(getattr(vehicle, "robot_ip", "") or "").strip()
    if not robot_ip:
        robot_ip = "simulator"
    cfg, active_profile = load_effective_docking_config(
        base_cfg,
        robot_ip=robot_ip,
        profile_path=docking_profile_path(status_path.parent),
    )
    # A taught marker target is optional; invalid/mismatched JSON is NOT silently
    # ignored during LIVE. It prevents an unsafe, incorrectly calibrated run.
    taught_target = (
        load_marker_target(
            marker_target_path(status_path.parent, dock_mode=marker_target_mode), robot_ip=robot_ip,
            tag_id=int(cfg["tag_id"]),
        )
        if (live or postdock_monitor) and dock_mode == "marker" else None  # CLASSIC ignores the optional target.
    )
    if dock_mode == "marker" and taught_target is None:
        raise ValueError(f"{marker_target_mode} docking requires its own saved marker target; run PREVIEW for this mode and save JSON first")
    border_pose_enabled = marker_target_mode in MARKER_BORDER_TARGET_MODES and (
        (not live and not postdock_monitor)
        or (taught_target or {}).get("camera_pose_model") == MARKER_BORDER_POSE_MODEL
    )
    mode5_final = bool(live and marker_target_mode == "marker_two_stage_final")
    mode5_speed_cap = None
    if live and marker_target_mode in ("marker_two_stage", "marker_two_stage_final"):
        from .two_stage_docking import require_stage_target, require_final_owner
        require_stage_target(two_stage_plan, marker_target_mode, taught_target)
        if mode5_final:
            require_final_owner(vehicle, action_id)
            if not callable(two_stage_guard):
                raise ValueError("MODE5_FEEDBACK_REQUIRED: 2차 DO2/충전기 감시 필요")
            mode5_speed_cap = float(two_stage_plan["speed_cap_mps"])
    mode6_probe = bool(live and marker_target_mode == "marker_reapproach" and reapproach_probe)
    mode6_trigger_latched = False
    if live and marker_target_mode == "marker_reapproach":
        if not isinstance(reapproach_plan, Mapping) or reapproach_plan.get("version") != "REAPPROACH_V26" or taught_target != reapproach_plan.get("target"):
            raise ValueError("MODE6_TARGET_CHANGED: 6번 정답 사전검증/실행 중 변경 확인 필요")
        if not mode6_probe and getattr(vehicle, "_mode6_return_verified_action", None) != action_id:
            raise ValueError("MODE6_RETURN_REQUIRED: 같은 세션의 직전 위치 복귀 확인 필요")
    preview_choice = None
    if not live and not postdock_monitor:
        from .camera_mode_selection import PreviewSelection
        preview_choice = PreviewSelection(status_path.parent, robot_ip=robot_ip,
            initial_revision=preview_selection_revision)
    # No 2-snapshot steering polarity prerequisite. Low-speed trial uses the
    # marker_creep defaults; the raw X divergence stop remains enabled.
    marker_x_sign = -1.0
    marker_yaw_sign = -1.0
    if taught_target is not None:
        if taught_target.get("marker_dictionary") != str(cfg.get("marker_dictionary", "DICT_4X4_50")):
            raise ValueError("taught marker dictionary differs from current docking configuration")
        if taught_target.get("camera_mount") != dict(cfg.get("camera_mount", {})):
            raise ValueError("camera mount changed since target capture; capture a new target")
        if int(taught_target.get("camera_rotation_deg", -1)) != int(cfg.get("camera", {}).get("rotation_deg", 0)):
            raise ValueError("camera rotation changed since target capture; capture a new target")
        if abs(float(taught_target.get("tag_size_m", -1)) - float(cfg.get("tag_size_m", 0))) > 1e-9:
            raise ValueError("tag size changed since target capture; capture a new target")
        if taught_target.get("camera_serial") != str(cfg.get("camera", {}).get("serial", "") or ""):
            raise ValueError("camera serial changed since target capture; capture a new target")
        # Preserve existing obstacle guards and phased steering, but aim the
        # final approach at the taught depth and accompanying LiDAR wall range.
        # A saved target is NOT a force-motion / safety bypass.
        cfg = dict(cfg)
        cfg["visual_servo"] = dict(cfg.get("visual_servo", {}))
        cfg["visual_servo"]["final_tag_depth_m"] = float(taught_target["z_m"])
        cfg["visual_servo"]["final_tag_depth_tolerance_m"] = float(taught_target["z_tolerance_m"])
        if taught_target.get("base_wall_distance_m") is not None:
            cfg["visual_servo"]["final_base_wall_distance_m"] = float(taught_target["base_wall_distance_m"])
    telemetry_path = preview_telemetry_path(preview_path)
    manual_stage = str(manual_stage or "").strip().lower()
    if manual_stage not in {"", "centerline", "yaw", "straight"}:
        raise ValueError("manual_stage must be centerline, yaw, or straight")
    if manual_stage and not live:
        raise ValueError("manual_stage requires live=True")
    session_id = uuid.uuid4().hex
    mode3_dz_producer = bool((live or postdock_monitor) and dock_mode == "marker"
                            and marker_target_mode in ("marker_charge_creep", "marker_pin_insert", "marker_two_stage", "marker_two_stage_final", "marker_reapproach"))
    mode3_producer_started = False
    if mode3_dz_producer:
        from .marker_charge_observer import begin_mode3_dz_producer, require_mode3_dz_target_continuity
        if postdock_monitor:
            # LIVE and the observer open the saved target independently. Refuse
            # a changed calibration even during this brief camera handoff gap.
            require_mode3_dz_target_continuity(vehicle, action_id=action_id, target=taught_target)
    run_mode = f"STAGE_{manual_stage.upper()}" if manual_stage else (("MARKER_LIVE" if dock_mode == "marker" else "LIVE") if live else "PREVIEW")
    start_wall = time.time()
    # Remove the previous run's final JPEG immediately.  If the new camera open
    # fails, the WebUI must not make a frozen old frame look like a live stream.
    start_mono = time.monotonic()
    last_status_write = 0.0
    status_write_error_count = 0
    status_last_write_error = ""
    last_preview_write = 0.0
    preview_task: Optional[asyncio.Task[Any]] = None
    laser_task: Optional[asyncio.Task[Any]] = None
    imu_task: Optional[asyncio.Task[Any]] = None
    motion_io_task: asyncio.Task[Any] | None = None
    visual_stop_task: asyncio.Task[str] | None = None
    latest_laser_points: list[list[float]] = []
    latest_laser_mono: float | None = None
    laser_last_error = ""
    laser_latency_ms: float | None = None
    laser_source = "-"
    laser_schema = "-"
    laser_attempts: list[str] = []
    laser_diagnostics: list[str] = []
    laser_step_param: int | None = None
    laser_poll_count = 0
    latest_imu_attitude: ImuAttitude | None = None
    latest_imu_mono: float | None = None
    imu_last_error = ""
    imu_latency_ms: float | None = None
    imu_source = "-"
    imu_schema = "-"
    imu_poll_count = 0
    preview_seq = 0
    preview_drop_count = 0
    preview_last_complete_mono: Optional[float] = None
    preview_last_duration_ms: Optional[float] = None
    preview_window_started = time.monotonic()
    preview_window_completed = 0
    preview_fps_actual = 0.0
    camera_window_started = time.monotonic()
    camera_window_frames = 0
    camera_loop_hz = 0.0
    camera_cfg = cfg.get("camera", {}) if isinstance(cfg.get("camera", {}), Mapping) else {}
    preview_fps = max(1.0, min(30.0, float(camera_cfg.get("web_preview_fps", 20.0))))
    preview_interval_s = 1.0 / preview_fps
    preview_jpeg_quality = max(45, min(95, int(camera_cfg.get("web_preview_jpeg_quality", 78))))
    runtime_limit = float(max_runtime_s if max_runtime_s is not None else (cfg.get("live_max_runtime_s", 300.0) if live else 300.0))
    runtime_limit = max(1.0, min(runtime_limit, 1800.0))
    recording_cfg = cfg.get("recording", {}) if isinstance(cfg.get("recording", {}), Mapping) else {}
    if postdock_monitor:
        # A persistent camera observer must not fill disk with endless recordings.
        recording_cfg = {**recording_cfg, "enabled": False}
    recorder = DockingSessionRecorder(
        status_path.parent / "seer-docking-recordings",
        session_id=session_id,
        started_at=start_wall,
        robot_ip=str(getattr(vehicle, "robot_ip", "") or ""),
        action_id=action_id,
        run_mode=run_mode,
        config=recording_cfg,
    )
    alignment_pose_window = MarkerPoseWindow()
    last_alignment_frame = None
    last_recorded_lifecycle: tuple[str, str, str] | None = None

    def publish(status: str, phase: str, message: str, **fields: Any) -> None:
        nonlocal last_status_write, status_write_error_count, status_last_write_error, last_recorded_lifecycle
        if camera_session is None:
            return  # A rejected contender must not overwrite the owner's UI.
        now = time.time()
        payload = {
            "schema": 1,
            "camera_handoff_version": "CAMERA_HANDOFF_V19",
            "session_id": session_id,
            "updated_at": now,
            "started_at": start_wall,
            "status": status,
            "run_mode": run_mode,
            "dock_mode": dock_mode,
            "marker_target_mode": marker_target_mode,
            "preview_selection_revision": preview_choice.revision if preview_choice is not None else None,
            "two_stage_phase": (2 if mode5_final else 1) if marker_target_mode in ("marker_two_stage", "marker_two_stage_final") else None,
            "two_stage_speed_cap_mm_s": None if mode5_speed_cap is None else mode5_speed_cap * 1000.,
            "camera_docking_completed": bool(postdock_monitor),
            "camera_monitor_active": bool(postdock_monitor),
            "manual_stage": manual_stage or "",
            "phase": phase,
            "message": message,
            "action_id": action_id,
            "robot_ip": str(getattr(vehicle, "robot_ip", "") or ""),
            "docking_profile_applied": bool(active_profile),
            "docking_profile_robot_ip": str((active_profile or {}).get("robot_ip", robot_ip) or robot_ip),
            "docking_profile_updated_at": (active_profile or {}).get("updated_at"),
            "robot_model_name": str(cfg.get("robot_model", {}).get("name", "") or ""),
            "robot_model_geometry_source": str(cfg.get("robot_model", {}).get("geometry_source", "") or ""),
            "camera_serial_profile": str(cfg.get("camera", {}).get("serial", "") or ""),
            "camera_mount_x_m": float(cfg.get("camera_mount", {}).get("xyz_m", [0.0])[0]),
            "camera_mount_y_m": float(cfg.get("camera_mount", {}).get("xyz_m", [0.0, 0.0])[1]),
            "camera_mount_z_m": float(cfg.get("camera_mount", {}).get("xyz_m", [0.0, 0.0, 0.0])[2]),
            "camera_mount_roll_deg": float(cfg.get("camera_mount", {}).get("rpy_deg", [0.0])[0]),
            "camera_mount_pitch_deg": float(cfg.get("camera_mount", {}).get("rpy_deg", [0.0, 0.0])[1]),
            "camera_mount_yaw_deg": float(cfg.get("camera_mount", {}).get("rpy_deg", [0.0, 0.0, 0.0])[2]),
            "chassis_head_m": float(cfg.get("robot_model", {}).get("chassis_head_m", 0.4791)),
            "chassis_tail_m": float(cfg.get("robot_model", {}).get("chassis_tail_m", 0.4791)),
            "chassis_width_m": float(cfg.get("robot_model", {}).get("chassis_width_m", 0.593)),
            "rotation_center_x_m": float(cfg.get("robot_model", {}).get("rotation_center_x_m", 0.0)),
            "rotation_center_y_m": float(cfg.get("robot_model", {}).get("rotation_center_y_m", 0.0)),
            **recorder.status_fields(),
            **fields,
        }
        try:
            _atomic_json(status_path, payload)
            last_status_write = now
            status_last_write_error = ""
        except (OSError, TimeoutError) as exc:
            status_write_error_count += 1
            status_last_write_error = f"{type(exc).__name__}: {exc}"
        lifecycle = (str(status), str(phase), str(message))
        if lifecycle != last_recorded_lifecycle:
            recorder.log_telemetry(
                {
                    "timestamp_epoch_s": now,
                    "status": status,
                    "phase": phase,
                    "note": message,
                    "dock_mode": dock_mode,
                    "blocked": bool(getattr(vehicle, "_blocked", False)),
                    "emergency": bool(getattr(vehicle, "_emergency", False)),
                    **fields,
                }
            )
            last_recorded_lifecycle = lifecycle

    camera_cfg = dict(cfg.get("camera", {}))
    tracking_cfg = dict(cfg.get("marker_tracking", {}))
    display_hold_s = max(0.0, min(2.0, float(tracking_cfg.get("display_hold_s", 0.50))))
    display_pose_filter = _StableDisplayPoseFilter(
        median_window=int(tracking_cfg.get("display_pose_median_window", 17)),
        moving_median_window=int(tracking_cfg.get("display_moving_median_window", 3)),
        position_deadband_m=float(tracking_cfg.get("display_position_deadband_m", 0.0008)),
        position_slow_alpha=float(tracking_cfg.get("display_position_slow_alpha", 0.08)),
        position_moving_alpha=float(tracking_cfg.get("display_position_moving_alpha", 0.28)),
        position_fast_alpha=float(tracking_cfg.get("display_position_fast_alpha", 0.50)),
        position_fast_threshold_m=float(tracking_cfg.get("display_position_fast_threshold_m", 0.025)),
        yaw_hold_deadband_deg=float(tracking_cfg.get("display_yaw_hold_deadband_deg", 0.18)),
        yaw_slow_alpha=float(tracking_cfg.get("display_yaw_slow_alpha", 0.05)),
        yaw_moving_alpha=float(tracking_cfg.get("display_yaw_moving_alpha", 0.28)),
        yaw_fast_alpha=float(tracking_cfg.get("display_yaw_fast_alpha", 0.50)),
        yaw_fast_threshold_deg=float(tracking_cfg.get("display_yaw_fast_threshold_deg", 1.20)),
    )
    last_display_metrics: dict[str, Any] | None = None
    last_display_seen_mono: float | None = None
    source = None
    source_holder = {}
    camera_session = None
    smoother = None
    camera_lease: Optional[CameraLease] = None
    control_probe_response: Any = None
    last_motion_response: Any = None
    last_motion_error = ""
    last_runtime_fields: dict[str, Any] = {}
    first_frame_seen = False
    final_phase = "ABORTED"
    final_message = "도킹 중단"
    try:
        camera_session = await begin_camera_session(
            vehicle, camera_cfg, live=live, action_id=action_id, timeout_s=10.0)
        if mode3_dz_producer:
            begin_mode3_dz_producer(vehicle, action_id=action_id, producer_id=session_id,
                                   target=taught_target, marker_target_mode=marker_target_mode)
            mode3_producer_started = True
        _clear_stale_preview(preview_path)
        if live:
            if manual_stage:
                publish("starting", "STAGE_START", f"수동 단계 테스트 시작: {manual_stage} (자동 복구 없음)")
            else:
                publish("starting", "LIVE_START", "실물 도킹 시작 준비 중입니다")
        else:
            publish("starting", "CAMERA_OPEN", "RealSense 카메라를 여는 중입니다")
        if live:
            # 실제 이동 가능 여부를 카메라 점유보다 먼저 확인한다. CONTROL/STATE 문제라면
            # RealSense를 열었다 닫는 부수효과 없이 즉시 원인을 표시할 수 있다.
            control_probe_response, control_health, _mode_warning = await _live_control_preflight(
                vehicle, cfg, publish
            )

        camera_lease = CameraLease.for_camera(
            camera_cfg,
            robot_ip=str(getattr(vehicle, "robot_ip", "") or ""),
            action_id=action_id,
            run_mode=run_mode,
        )
        try:
            camera_wait_s = (
                max(0.0, min(10.0, float(camera_cfg.get("live_handoff_wait_s", 5.0))))
                if live else 0.0
            )
            if live:
                publish(
                    "starting",
                    "CAMERA_HANDOFF",
                    "PREVIEW camera release 확인 후 LIVE RealSense ownership을 인계받는 중입니다",
                    camera_handoff_wait_s=camera_wait_s,
                    control_probe_response=control_probe_response,
                )
            acquire_async = getattr(camera_lease, "acquire_async", None)
            if callable(acquire_async):
                await acquire_async(wait_timeout_s=camera_wait_s)
            else:
                # Compatibility for old test doubles; production uses the
                # cancellation-aware async poller, never a detached thread.
                camera_lease.acquire(wait_timeout_s=0.0)
        except CameraBusyError as exc:
            raise RuntimeError(f"CAMERA_BUSY: {exc}") from exc
        camera_type = str(camera_cfg.get("type", "usb") or "usb").lower()
        camera_rotation_deg = int(camera_cfg.get("rotation_deg", 0) or 0)
        camera_profile = (
            f"{int(camera_cfg.get('width', 640))}x{int(camera_cfg.get('height', 480))}"
            f"@{int(camera_cfg.get('fps', 30))} RGB-D · rotate={camera_rotation_deg}deg"
        )
        open_timeout_s = max(1.0, float(camera_cfg.get("open_timeout_s", 6.0)))
        camera_probe_status = "N/A"
        camera_probe: dict[str, Any] = {}
        if camera_type in {"realsense", "intel_realsense", "rgbd"}:
            probe_mode = str(camera_cfg.get("probe_mode", "quick") or "quick").strip().lower()
            publish(
                "starting",
                "CAMERA_PROBE",
                f"RealSense ownership secured; checking {camera_profile}",
                camera_owner_pid=os.getpid(),
                camera_lease=str(camera_lease.path),
                camera_profile=camera_profile,
                camera_open_timeout_s=open_timeout_s,
                camera_probe_status="running",
            )
            if probe_mode in {"full", "diagnostic", "open"}:
                camera_probe = await camera_thread_call(
                    probe_realsense_camera,
                    camera_cfg,
                    timeout_s=open_timeout_s,
                )
            else:
                # Default path is intentionally lightweight: validate device/profile
                # without starting the stream, then let the Adapter open it once.
                camera_probe = await camera_thread_call(probe_realsense_camera_quick, camera_cfg)
            if not bool(camera_probe.get("ok", False)):
                code = str(camera_probe.get("code", "OPEN_FAILED") or "OPEN_FAILED")
                detail = str(camera_probe.get("message", "RealSense probe failed") or "RealSense probe failed")
                camera_probe_status = code
                publish(
                    "failed",
                    "CAMERA_OPEN_FAILED",
                    f"{code}: {detail}",
                    camera_owner_pid=os.getpid(),
                    camera_profile=camera_profile,
                    camera_open_timeout_s=open_timeout_s,
                    camera_probe_status=code,
                    camera_probe=camera_probe,
                )
                raise CameraOpenError(f"{code}: {detail}")
            camera_probe_status = str(camera_probe.get("code", "OK_FAST") or "OK_FAST")
            selected_profile = camera_probe.get("selected")
            if isinstance(selected_profile, Mapping):
                selected_width = int(selected_profile.get("width", camera_cfg.get("width", 640)))
                selected_height = int(selected_profile.get("height", camera_cfg.get("height", 480)))
                selected_fps = int(selected_profile.get("fps", camera_cfg.get("fps", 30)))
                selected_color_format = str(selected_profile.get("color_format", "bgr8") or "bgr8")
                camera_cfg.update(
                    {
                        "width": selected_width,
                        "height": selected_height,
                        "fps": selected_fps,
                        "color_format": selected_color_format,
                    }
                )
                camera_profile = (
                    f"{selected_width}x{selected_height}@{selected_fps} RGB-D/{selected_color_format} "
                    f"· rotate={camera_rotation_deg}deg"
                )
                if bool(selected_profile.get("fallback", False)):
                    camera_profile += " · AUTO FALLBACK"
            publish(
                "starting",
                "CAMERA_OPEN",
                f"RealSense profile OK; opening {camera_profile} in Adapter",
                camera_owner_pid=os.getpid(),
                camera_lease=str(camera_lease.path),
                camera_profile=camera_profile,
                camera_open_timeout_s=open_timeout_s,
                camera_probe_status=camera_probe_status,
                camera_probe=camera_probe,
            )
            if probe_mode in {"full", "diagnostic", "open"}:
                # Only deep diagnostic mode opens/closes the device before the
                # Adapter, so only that mode needs a release delay.
                await asyncio.sleep(max(0.0, min(1.0, float(camera_cfg.get("probe_release_delay_s", 0.10)))))
        else:
            publish(
                "starting",
                "CAMERA_OPEN",
                f"Camera ownership secured; opening {camera_profile}",
                camera_owner_pid=os.getpid(),
                camera_lease=str(camera_lease.path),
                camera_profile=camera_profile,
            )
        try:
            source = await camera_thread_call(
                create_camera_source,
                camera_cfg,
                cfg.get("camera_calibration"),
                on_result=lambda opened: source_holder.update(source=opened),
            )
        except Exception as exc:
            if camera_type in {"realsense", "intel_realsense", "rgbd"}:
                raise CameraOpenError(f"ADAPTER_OPEN_FAILED: {type(exc).__name__}: {exc}") from exc
            raise
        publish(
            "starting",
            "CAMERA_READY",
            "RealSense camera opened; initializing tracker",
            camera_owner_pid=os.getpid(),
            camera_profile=camera_profile,
            camera_probe_status=camera_probe_status,
            camera_probe=camera_probe,
            camera_open_timeout_s=open_timeout_s,
        )
        detector = SquareMarkerPoseDetector(
            source.camera_matrix,
            source.distortion,
            cfg["tag_size_m"],
            cfg["tag_id"],
            cfg.get("marker_dictionary", "DICT_4X4_50"),
            corner_smoothing_alpha=float(tracking_cfg.get("corner_smoothing_alpha", 1.0)),
            corner_median_window=int(tracking_cfg.get("corner_median_window", 5)),
            corner_outlier_px=float(tracking_cfg.get("corner_outlier_px", 1.0)),
            corner_motion_reset_px=float(tracking_cfg.get("corner_motion_reset_px", 18.0)),
            coherent_scale_filter=bool(_mode3_camera_only_pose(dock_mode, marker_target_mode)
                                       or marker_target_mode in ("marker_pin_insert", "marker_two_stage", "marker_two_stage_final", "marker_reapproach")),
            max_tracking_misses=int(tracking_cfg.get("max_missed_frames", 5)),
            angle_median_window=int(tracking_cfg.get("angle_median_window", 7)),
            angle_hold_deadband_deg=float(tracking_cfg.get("angle_hold_deadband_deg", 0.2)),
            angle_slow_alpha=float(tracking_cfg.get("angle_slow_alpha", 0.1)),
            angle_fast_alpha=float(tracking_cfg.get("angle_fast_alpha", 0.55)),
            angle_fast_threshold_deg=float(tracking_cfg.get("angle_fast_threshold_deg", 2.0)),
            angle_oblique_deadband_gain=float(tracking_cfg.get("angle_oblique_deadband_gain", 0.015)),
            angle_max_hold_deadband_deg=float(tracking_cfg.get("angle_max_hold_deadband_deg", 1.2)),
            pose_candidate_error_margin_px=float(tracking_cfg.get("pose_candidate_error_margin_px", 0.35)),
            min_angle_marker_side_px=float(tracking_cfg.get("min_angle_marker_side_px", 14.0)),
            angle_reliability_hysteresis_px=float(tracking_cfg.get("angle_reliability_hysteresis_px", 2.0)),
            max_reprojection_error_px=_motion_reprojection_limit(cfg, dock_mode, marker_target_mode),
            border_line_refinement=border_pose_enabled,
        )
        depth_cfg = dict(camera_cfg.get("depth", {}))
        depth_enabled = bool(getattr(source, "has_depth", False) and depth_cfg.get("enabled", True))
        if live and bool(depth_cfg.get("required_for_live", True)) and not depth_enabled:
            raise RuntimeError("LIVE 도킹은 RealSense metric depth가 필요합니다")
        t_b_c = _mount_transform(cfg)
        t_m_d = _matrix4(cfg, "t_marker_dock")
        fusion_cfg = dict(cfg.get("pose_fusion", {}))
        lidar_cfg = dict(fusion_cfg.get("lidar", {}))
        # Marker alignment uses the camera pose, independent of the classic sensor fusion configuration.
        mode3_camera_only = _mode3_camera_only_pose(dock_mode, marker_target_mode)
        imu_cfg = dict(fusion_cfg.get("imu", {}))
        localization_cfg = dict(fusion_cfg.get("seer_localization", {}))
        lidar_enabled = bool(lidar_cfg.get("enabled", True)) and not mode3_camera_only
        lidar_poll_hz = max(0.5, min(10.0, float(lidar_cfg.get("poll_hz", 3.0))))
        lidar_poll_interval_s = 1.0 / lidar_poll_hz
        lidar_step = max(0, int(lidar_cfg.get("step", 8)))
        lidar_max_age_s = max(0.15, float(lidar_cfg.get("max_age_s", 0.8)))
        lidar_failure_retry_s = max(0.5, min(10.0, float(lidar_cfg.get("failure_retry_s", 2.0))))
        laser_next_poll_mono = 0.0
        imu_enabled = bool(imu_cfg.get("enabled", True))
        imu_poll_hz = max(0.5, min(5.0, float(imu_cfg.get("poll_hz", 2.0))))
        imu_poll_interval_s = 1.0 / imu_poll_hz
        imu_max_age_s = max(0.15, float(imu_cfg.get("max_age_s", 0.75)))
        imu_failure_retry_s = max(0.5, min(10.0, float(imu_cfg.get("failure_retry_s", 2.0))))
        imu_yaw_rate_weight = max(0.0, min(1.0, float(imu_cfg.get("yaw_rate_imu_weight", 0.70))))
        imu_next_poll_mono = 0.0
        imu_yaw_fusion = ImuMapYawFusion(
            map_correction_gain=float(imu_cfg.get("map_yaw_correction_gain", 0.20)),
            max_map_innovation_deg=float(imu_cfg.get("max_map_yaw_innovation_deg", 12.0)),
            max_imu_step_deg=float(imu_cfg.get("max_imu_step_deg", 45.0)),
            max_imu_rate_rps=float(imu_cfg.get("max_imu_rate_rps", 2.5)),
            yaw_rate_alpha=float(imu_cfg.get("yaw_rate_alpha", 0.35)),
            yaw_rate_deadband_rps=float(imu_cfg.get("yaw_rate_deadband_rps", 0.004)),
        )
        tag_localization_fusion = SeerTagRelativeFusion(
            position_correction_gain=float(localization_cfg.get("position_correction_gain", 0.12)),
            yaw_correction_gain=float(localization_cfg.get("yaw_correction_gain", 0.10)),
            stationary_gain_scale=float(localization_cfg.get("stationary_gain_scale", 1.0)),
            max_position_innovation_m=float(localization_cfg.get("max_position_innovation_m", 0.25)),
            max_yaw_innovation_deg=float(localization_cfg.get("max_yaw_innovation_deg", 15.0)),
            min_measurement_confidence=float(localization_cfg.get("min_measurement_confidence", 0.30)),
            stationary_lock_enabled=bool(localization_cfg.get("stationary_lock_enabled", True)),
            stationary_v_threshold_mps=float(localization_cfg.get("stationary_v_threshold_mps", 0.006)),
            stationary_w_threshold_rps=float(localization_cfg.get("stationary_w_threshold_rps", 0.010)),
            stationary_map_step_m=float(localization_cfg.get("stationary_map_step_m", 0.008)),
            stationary_map_step_yaw_deg=float(localization_cfg.get("stationary_map_step_yaw_deg", 0.20)),
            pnp_anchor_window=int(localization_cfg.get("pnp_anchor_window", 9)),
            pnp_anchor_max_position_spread_m=float(localization_cfg.get("pnp_anchor_max_position_spread_m", 0.10)),
            pnp_anchor_max_yaw_spread_deg=float(localization_cfg.get("pnp_anchor_max_yaw_spread_deg", 8.0)),
            pnp_moving_position_gain_scale=float(localization_cfg.get("pnp_moving_position_gain_scale", 0.10)),
            pnp_moving_yaw_gain_scale=float(localization_cfg.get("pnp_moving_yaw_gain_scale", 0.08)),
        )
        world_lock_cfg = dict(localization_cfg.get("world_axis_lock", {})) if isinstance(localization_cfg.get("world_axis_lock", {}), Mapping) else {}
        world_axis_lock_enabled = bool(world_lock_cfg.get("enabled", True)) and dock_mode != "marker"
        world_axis_lock_required_samples = max(3, min(15, int(world_lock_cfg.get("samples", 7))))
        world_axis_lock_max_position_spread_m = max(0.002, float(world_lock_cfg.get("max_position_spread_m", 0.025)))
        world_axis_lock_max_yaw_spread_rad = math.radians(max(0.10, float(world_lock_cfg.get("max_yaw_spread_deg", 1.5))))
        world_axis_lock_max_age_s = max(5.0, float(world_lock_cfg.get("persist_max_age_s", 900.0)))
        world_axis_lock_candidates: deque[tuple[float, float, float]] = deque(maxlen=world_axis_lock_required_samples)
        world_axis_lock_sample_count = 0
        world_axis_lock_file = _world_axis_lock_path(status_path)
        world_axis_locked = False
        world_axis_lock_source = "-"
        world_axis_lock_saved_at: float | None = None
        world_axis_lock_loaded = False
        # After the first centreline + yaw alignment, rebuild the marker centre
        # axis with the *same* measurement/median path used for the initial lock:
        # LIDAR_WALL + RGB/AprilTag centre -> map-frame anchor candidates ->
        # short stable median -> freeze the refreshed anchor.  The refresh still
        # happens only after yaw verification, but it deliberately does not add
        # a second, stricter "stationary fresh-scan" acceptance policy that can
        # reject data the initial axis builder itself would accept.
        world_axis_refresh_enabled = bool(world_lock_cfg.get("post_yaw_refresh_enabled", True))
        world_axis_refresh_required_samples = max(
            3, min(15, int(world_lock_cfg.get("post_yaw_refresh_samples", world_axis_lock_required_samples)))
        )
        world_axis_refresh_max_position_spread_m = max(
            0.002,
            float(world_lock_cfg.get("post_yaw_refresh_max_position_spread_m", world_axis_lock_max_position_spread_m)),
        )
        world_axis_refresh_max_yaw_spread_rad = math.radians(
            max(0.10, float(world_lock_cfg.get("post_yaw_refresh_max_yaw_spread_deg", math.degrees(world_axis_lock_max_yaw_spread_rad))))
        )
        # The initial world axis may be built while the marker is small and the
        # view is oblique.  After coarse yaw, a much better RGB-centre + LiDAR
        # window can therefore move the anchor by more than a few centimetres.
        # Treat 60 mm / 2 deg as a *direct-accept* band, not a hard rejection
        # boundary.  A larger but still physically plausible correction must be
        # repeated by a second independent stable window before it is accepted.
        # Only the wider hard sanity bound is fail-closed.
        world_axis_refresh_direct_accept_shift_m = max(
            0.01, float(world_lock_cfg.get("post_yaw_refresh_direct_accept_shift_m", 0.060))
        )
        world_axis_refresh_direct_accept_yaw_shift_rad = math.radians(
            max(0.25, float(world_lock_cfg.get("post_yaw_refresh_direct_accept_yaw_shift_deg", 2.0)))
        )
        world_axis_refresh_max_shift_m = max(
            world_axis_refresh_direct_accept_shift_m,
            float(world_lock_cfg.get("post_yaw_refresh_max_shift_m", 0.350)),
        )
        world_axis_refresh_max_yaw_shift_rad = math.radians(
            max(
                math.degrees(world_axis_refresh_direct_accept_yaw_shift_rad),
                float(world_lock_cfg.get("post_yaw_refresh_max_yaw_shift_deg", 8.0)),
            )
        )
        world_axis_refresh_confirm_position_m = max(
            0.002, float(world_lock_cfg.get("post_yaw_refresh_confirm_position_m", 0.025))
        )
        world_axis_refresh_confirm_yaw_rad = math.radians(
            max(0.10, float(world_lock_cfg.get("post_yaw_refresh_confirm_yaw_deg", 1.0)))
        )
        world_axis_refresh_timeout_s = max(
            0.5, float(world_lock_cfg.get("post_yaw_refresh_timeout_s", 2.5))
        )
        world_axis_refresh_max_count = max(
            0, min(2, int(world_lock_cfg.get("post_yaw_refresh_max_count", 1)))
        )
        world_axis_refresh_candidates: deque[tuple[float, float, float]] = deque(
            maxlen=world_axis_refresh_required_samples
        )
        world_axis_refresh_count = 0
        world_axis_refresh_last_laser_mono: float | None = None
        world_axis_refresh_hold_since: float | None = None
        world_axis_refresh_position_spread_m: float | None = None
        world_axis_refresh_yaw_spread_rad: float | None = None
        world_axis_refresh_position_inliers = 0
        world_axis_refresh_yaw_inliers = 0
        world_axis_refresh_shift_m: float | None = None
        world_axis_refresh_yaw_shift_rad: float | None = None
        world_axis_refresh_reject_reason = ""
        # Large-but-plausible post-yaw corrections are not accepted from one
        # stable window alone.  Store the first window and require a second
        # independent stable window to agree before replacing the frozen axis.
        world_axis_refresh_pending_anchor: tuple[float, float, float] | None = None
        world_axis_refresh_pending_reason = ""

        # v5 near-field axis refresh.  The 108 s field run was well aligned at
        # the post-yaw hand-off (DU ~= 0 px), but the marker drifted to about
        # -10 px by the final stop.  Collect a second map-frame marker-axis
        # median from *fresh* LiDAR samples once the camera is close enough that
        # the RGB marker centre is well resolved.  This refresh is independent
        # of the existing post-yaw refresh and is mandatory for a successful
        # automatic dock when enabled.
        # Canonical v6 keys follow the handoff requirement.  The v5
        # ``near_field_*`` names remain read-only aliases so an older docking
        # config can still be inspected/replayed without changing semantics.
        near_axis_refresh_enabled = bool(
            world_lock_cfg.get(
                "near_axis_refresh_required",
                world_lock_cfg.get("near_field_refresh_enabled", True),
            )
        )
        near_axis_refresh_activation_depth_m = max(
            0.55,
            float(
                world_lock_cfg.get(
                    "near_axis_refresh_depth_m",
                    world_lock_cfg.get("near_field_refresh_activation_depth_m", 0.78),
                )
            ),
        )
        near_axis_refresh_force_hold_depth_m = min(
            near_axis_refresh_activation_depth_m - 0.02,
            max(
                0.54,
                float(
                    world_lock_cfg.get(
                        "near_axis_force_stop_depth_m",
                        world_lock_cfg.get("near_field_refresh_force_hold_depth_m", 0.68),
                    )
                ),
            ),
        )
        near_axis_refresh_required_samples = max(
            3,
            min(
                11,
                int(
                    world_lock_cfg.get(
                        "near_axis_valid_samples",
                        world_lock_cfg.get("near_field_refresh_samples", 5),
                    )
                ),
            ),
        )
        near_axis_refresh_min_inliers = max(
            3,
            min(
                near_axis_refresh_required_samples,
                int(world_lock_cfg.get("near_axis_min_inliers", max(3, near_axis_refresh_required_samples - 1))),
            ),
        )
        near_axis_refresh_relaxed_min_inliers = max(
            3,
            min(
                near_axis_refresh_min_inliers,
                int(world_lock_cfg.get("near_axis_relaxed_min_inliers", max(3, near_axis_refresh_min_inliers - 1))),
            ),
        )
        near_axis_refresh_relaxed_max_shift_m = max(
            0.001, float(world_lock_cfg.get("near_axis_relaxed_max_shift_m", 0.010))
        )
        near_axis_refresh_relaxed_max_yaw_shift_rad = math.radians(
            max(0.05, float(world_lock_cfg.get("near_axis_relaxed_max_yaw_shift_deg", 0.25)))
        )
        near_axis_refresh_max_position_spread_m = max(
            0.002,
            float(
                world_lock_cfg.get(
                    "near_axis_max_position_spread_m",
                    world_lock_cfg.get("near_field_refresh_max_position_spread_m", 0.015),
                )
            ),
        )
        near_axis_refresh_max_yaw_spread_rad = math.radians(
            max(
                0.10,
                float(
                    world_lock_cfg.get(
                        "near_axis_max_yaw_spread_deg",
                        world_lock_cfg.get("near_field_refresh_max_yaw_spread_deg", 1.0),
                    )
                ),
            )
        )
        near_axis_refresh_max_shift_m = max(
            0.005,
            float(
                world_lock_cfg.get(
                    "near_axis_max_shift_m",
                    world_lock_cfg.get("near_field_refresh_max_shift_m", 0.04),
                )
            ),
        )
        near_axis_refresh_max_yaw_shift_rad = math.radians(
            max(
                0.2,
                float(
                    world_lock_cfg.get(
                        "near_axis_max_yaw_shift_deg",
                        world_lock_cfg.get("near_field_refresh_max_yaw_shift_deg", 2.0),
                    )
                ),
            )
        )
        near_axis_refresh_max_hold_s = max(
            0.5,
            float(
                world_lock_cfg.get(
                    "near_axis_timeout_s",
                    world_lock_cfg.get("near_field_refresh_max_hold_s", 2.5),
                )
            ),
        )
        # v32: separate the time spent waiting for the chassis to become
        # physically still from the actual fresh-scan collection timeout.
        # The old single clock could expire while the controller briefly
        # bounced through precision-yaw states before a single valid scan was
        # collected.
        near_axis_refresh_settle_timeout_s = max(
            1.0, float(world_lock_cfg.get("near_axis_settle_timeout_s", 8.0))
        )
        near_axis_sync_yaw_gate_rad = math.radians(
            max(0.05, float(world_lock_cfg.get("near_axis_sync_yaw_gate_deg", 0.30)))
        )
        near_axis_refresh_max_count = max(
            0,
            min(
                1,
                int(
                    world_lock_cfg.get(
                        "near_axis_max_count",
                        world_lock_cfg.get("near_field_refresh_max_count", 1),
                    )
                ),
            ),
        )
        near_axis_refresh_candidates: deque[tuple[float, float, float]] = deque(
            maxlen=near_axis_refresh_required_samples
        )
        near_axis_refresh_count = 0
        near_axis_refresh_last_laser_mono: float | None = None
        near_axis_refresh_applied_depth_m: float | None = None
        near_axis_refresh_hold_since: float | None = None
        near_axis_sync_started_at: float | None = None
        near_axis_position_spread_m: float | None = None
        near_axis_yaw_spread_rad: float | None = None
        near_axis_position_inliers = 0
        near_axis_yaw_inliers = 0
        near_axis_joint_inliers = 0
        near_axis_raw_position_spread_m: float | None = None
        near_axis_raw_yaw_spread_rad: float | None = None
        near_axis_shift_m: float | None = None
        near_axis_yaw_shift_rad: float | None = None
        near_axis_reject_reason = ""
        # Physical stationarity evidence for the early near-field axis sync.
        # Raw SEER vx/w can spike while the chassis is actually still, so use
        # map pose + LiDAR wall span + IMU yaw-rate instead.
        near_axis_stationary_history: deque[tuple[float, float, float, float, float]] = deque(maxlen=64)
        near_axis_imu_rate_history: deque[tuple[float, float]] = deque(maxlen=64)

        # v31 continuous observation / bounded correction.  Once the stationary
        # near-field sync has produced a trustworthy dock axis, keep observing
        # fresh LiDAR+RGB marker-axis candidates while moving forward.  A stable
        # small bias may nudge the frozen map->dock anchor by at most a 1 mm-class
        # step; a larger disagreement up to 60 mm first stops and requires a second
        # independent window.  Inside the final RC->wall freeze distance the
        # control axis is immutable, although the live candidate delta continues
        # to be published for diagnostics.
        continuous_axis_enabled = bool(world_lock_cfg.get("continuous_axis_observation_enabled", True))
        continuous_axis_required_samples = max(3, min(11, int(world_lock_cfg.get("continuous_axis_samples", 5))))
        continuous_axis_min_inliers = max(3, min(
            continuous_axis_required_samples,
            int(world_lock_cfg.get("continuous_axis_min_inliers", max(3, continuous_axis_required_samples - 2))),
        ))
        continuous_axis_position_inlier_m = max(0.001, float(world_lock_cfg.get("continuous_axis_max_position_spread_m", 0.005)))
        continuous_axis_yaw_inlier_rad = math.radians(max(0.05, float(world_lock_cfg.get("continuous_axis_max_yaw_spread_deg", 0.30))))
        continuous_axis_start_depth_m = max(0.55, float(world_lock_cfg.get("continuous_axis_start_depth_m", 1.05)))
        continuous_axis_freeze_wall_distance_m = max(
            float(cfg.get("visual_servo", {}).get("final_base_wall_distance_m", 0.72)) + 0.03,
            float(world_lock_cfg.get("continuous_axis_freeze_wall_distance_m", 0.80)),
        )
        continuous_axis_small_delta_m = max(0.001, float(world_lock_cfg.get("continuous_axis_small_delta_m", 0.008)))
        continuous_axis_small_yaw_delta_rad = math.radians(max(0.05, float(world_lock_cfg.get("continuous_axis_small_yaw_delta_deg", 0.40))))
        continuous_axis_confirm_max_delta_m = max(
            continuous_axis_small_delta_m,
            float(world_lock_cfg.get("continuous_axis_confirm_max_delta_m", 0.060)),
        )
        continuous_axis_confirm_max_yaw_delta_rad = math.radians(max(
            math.degrees(continuous_axis_small_yaw_delta_rad),
            float(world_lock_cfg.get("continuous_axis_confirm_max_yaw_delta_deg", 2.0)),
        ))
        continuous_axis_confirm_match_m = max(0.001, float(world_lock_cfg.get("continuous_axis_confirm_match_m", 0.005)))
        continuous_axis_confirm_match_yaw_rad = math.radians(max(0.05, float(world_lock_cfg.get("continuous_axis_confirm_match_yaw_deg", 0.25))))
        continuous_axis_position_step_m = max(0.0001, min(0.002, float(world_lock_cfg.get("continuous_axis_position_step_m", 0.0010))))
        continuous_axis_yaw_step_rad = math.radians(max(0.005, min(0.10, float(world_lock_cfg.get("continuous_axis_yaw_step_deg", 0.03)))))
        continuous_axis_min_adjust_delta_m = max(0.00005, float(world_lock_cfg.get("continuous_axis_min_adjust_delta_m", 0.00030)))
        continuous_axis_min_adjust_yaw_rad = math.radians(max(0.005, float(world_lock_cfg.get("continuous_axis_min_adjust_yaw_deg", 0.02))))
        continuous_axis_candidates: deque[tuple[float, float, float]] = deque(maxlen=continuous_axis_required_samples)
        continuous_axis_last_laser_mono: float | None = None
        continuous_axis_pending_anchor: tuple[float, float, float] | None = None
        continuous_axis_confirmed_tracking = False
        continuous_axis_candidate_delta_m: float | None = None
        continuous_axis_candidate_yaw_delta_rad: float | None = None
        continuous_axis_position_spread_m: float | None = None
        continuous_axis_yaw_spread_rad: float | None = None
        continuous_axis_joint_inliers = 0
        continuous_axis_applied_step_m = 0.0
        continuous_axis_applied_yaw_step_rad = 0.0
        continuous_axis_adjustment_count = 0
        continuous_axis_final_freeze_latched = False
        continuous_axis_frozen = False
        continuous_axis_status = "WAIT_NEAR_SYNC"

        if world_axis_lock_enabled and manual_stage in {"yaw", "straight"}:
            restored = _load_world_axis_lock(
                world_axis_lock_file,
                robot_ip=str(getattr(vehicle, "robot_ip", "") or ""),
                max_age_s=world_axis_lock_max_age_s,
            )
            if restored is not None:
                anchor_pose, lock_meta = restored
                tag_localization_fusion.restore_anchor_pose(anchor_pose, frozen=True)
                world_axis_locked = True
                world_axis_lock_loaded = True
                world_axis_lock_source = str(lock_meta.get("source", "PERSISTED WORLD AXIS LOCK") or "PERSISTED WORLD AXIS LOCK")
                try:
                    world_axis_lock_sample_count = int(lock_meta.get("sample_count", world_axis_lock_required_samples) or world_axis_lock_required_samples)
                except (TypeError, ValueError):
                    world_axis_lock_sample_count = world_axis_lock_required_samples
                try:
                    world_axis_lock_saved_at = float(lock_meta.get("saved_at", 0.0) or 0.0)
                except (TypeError, ValueError):
                    world_axis_lock_saved_at = None

        min_localization_score = float(localization_cfg.get("min_score", 0.25))
        use_rgbd_for_pose_fusion = bool(fusion_cfg.get("use_rgbd_for_pose_fusion", False))
        params = DockParams(**cfg.get("dock_params", {}))
        mount_cfg = dict(cfg.get("camera_mount", {}))
        mount_xyz = list(mount_cfg.get("xyz_m", [0.0, 0.0, 0.0]))
        mount_rpy = list(mount_cfg.get("rpy_deg", [0.0, 0.0, 0.0]))
        controller = CameraVisualServoController(
            params,
            **cfg.get("visual_servo", {}),
            camera_forward_m=float(mount_xyz[0]),
            camera_left_m=float(mount_xyz[1]),
            camera_yaw_rad=math.radians(float(mount_rpy[2])),
        )
        if manual_stage or dock_mode == "marker":
            # Stage-test buttons are deliberately one-shot.  Never let the
            # visual controller initiate reverse/FOV recovery motion.  Safety
            # stops remain active, but a stop ends the stage instead of
            # automatically resuming it.
            controller.recovery_enabled = False
        safety = SafetyGate(params, **cfg.get("safety", {}))
        fov_guard = TagFovGuard(FovGuardParams(**dict(camera_cfg.get("fov_guard", {}))))
        smooth_cfg = dict(cfg.get("live_motion_smoothing", {}))
        if dock_mode == "marker":
            # Default classic dead-zones (3 mm/s, 8 mrad/s) would discard the
            # intentional last 2 mm/s crawl and fine camera yaw corrections.
            # This affects smoothing only; obstacle and robot safety stay on.
            smooth_cfg["linear_zero_epsilon_mps"] = 0.0005
            smooth_cfg["angular_zero_epsilon_rps"] = 0.0003
            smooth_cfg["phase_interlock"] = False
        smoother = LiveVelocitySmoother(
            max_linear_accel_mps2=float(smooth_cfg.get("max_linear_accel_mps2", 0.15)),
            max_linear_decel_mps2=float(smooth_cfg.get("max_linear_decel_mps2", 0.25)),
            max_angular_accel_rps2=float(smooth_cfg.get("max_angular_accel_rps2", 0.30)),
            max_angular_decel_rps2=float(smooth_cfg.get("max_angular_decel_rps2", 0.50)),
            linear_zero_epsilon_mps=float(smooth_cfg.get("linear_zero_epsilon_mps", 0.003)),
            angular_zero_epsilon_rps=float(smooth_cfg.get("angular_zero_epsilon_rps", 0.008)),
            max_dt_s=float(smooth_cfg.get("max_dt_s", 0.20)),
            phase_interlock=bool(smooth_cfg.get("phase_interlock", True)),
        )
        estimator: Optional[PlanarDockEKF] = None
        estimator_pose_reliable = False
        coarse_axis_history: deque[tuple[float, float, float]] = deque(maxlen=5)
        coarse_axis_min_side_px = float(tracking_cfg.get("min_coarse_axis_marker_side_px", 8.0))
        last_time = time.monotonic()
        last_v = float(getattr(vehicle, "_vx", 0.0) or 0.0)
        last_w = float(getattr(vehicle, "_w", 0.0) or 0.0)
        success_hold_since: Optional[float] = None
        final_success_hold_s = max(0.5, float(cfg.get("visual_servo", {}).get("final_success_hold_s", 3.0)))
        # v5 final acceptance is fail-closed on two independent metric errors:
        # (1) AMR rotation centre -> newest marker centre axis, and
        # (2) camera optical centre -> marker centre horizontal X.
        # Both use the configured precision gate (0.1 mm in production); yaw/depth/stationary checks remain additional
        # requirements rather than replacements.
        final_latched_lateral_tolerance_m = max(
            0.00005,
            float(cfg.get("visual_servo", {}).get("final_latched_lateral_tolerance_m", 0.002)),
        )
        final_latched_yaw_tolerance_rad = math.radians(
            max(0.02, float(cfg.get("visual_servo", {}).get("final_latched_yaw_tolerance_deg", 0.5)))
        )
        final_camera_x_tolerance_m = max(
            0.00005,
            float(cfg.get("visual_servo", {}).get("final_camera_x_tolerance_m", 0.002)),
        )
        # Terminal completion must not depend on raw SEER velocity fields: on
        # some controllers those fields contain short non-zero spikes even when
        # map pose, LiDAR wall distance and commanded motion are stationary.
        # FINAL_HOLD therefore uses a short independent physical-stability
        # window.  The strict sub-millimetre geometry is captured when FINAL_HOLD is
        # entered; after that, completion requires the chassis pose/wall range
        # to stay stable while zero motion is commanded.
        final_stationary_window_s = 1.20
        final_stationary_min_span_s = 0.70
        final_stationary_pose_span_m = 0.008
        final_stationary_yaw_span_rad = math.radians(0.35)
        final_stationary_wall_span_m = 0.008
        final_stationary_history: deque[tuple[float, float, float, float, float]] = deque(maxlen=96)
        # PREVIEW publishes a robust, stationary multi-frame teaching candidate.
        # No snapshot of a single noisy depth frame is accepted for 1mm teaching.
        marker_capture_history: deque[tuple[float, float, float, float, float, float]] = deque(maxlen=80)
        marker_corner_history: deque[tuple[float, list[list[float]]]] = deque(maxlen=80)
        mode3_optical_hold = mode3_camera_only
        marker_display_hold = MarkerDisplayHold() if mode3_optical_hold else None
        marker_control_filter = (PnpCreepStabilizer(max_age_s=0.85, preserve_short_dropouts=True)
                                 if mode3_optical_hold else PnpCreepStabilizer())
        marker_steer_trend = SteeringTrendVerifier()
        marker_yaw_tol = float((taught_target or {}).get('yaw_tolerance_deg', 1.0))
        marker_yaw_latch = NearDockYawHysteresis.for_tolerance(marker_yaw_tol)
        verify_tight_pose = live and dock_mode == "marker" and uses_tight_heading(
            marker_target_mode, marker_yaw_tol
        )
        precision_stop_started = None
        marker_conflict_guard = NearDockConflictGuard()
        # Per LIVE action: never accelerate out of the final crawl because
        # X/yaw becomes aligned or the marker is briefly lost/reacquired.
        marker_near_speed_guard = (
            Mode3NearApproachSpeedGuard(dict(taught_target, final_approach_speed_mps=.010) if mode5_final else taught_target)
            if live and mode3_camera_only and taught_target is not None else None
        )
        marker_last_proposal = None
        last_target_refresh_mono = 0.0
        final_hold_reference: dict[str, float] | None = None
        final_hold_stationary_confirmed = False
        final_hold_position_span_m = float("inf")
        final_hold_yaw_span_rad = float("inf")
        final_hold_wall_span_m = float("inf")
        last_visual_valid_mono: Optional[float] = None
        control_visual_grace_s = max(0.0, min(0.35, float(camera_cfg.get("control_visual_grace_s", 0.20))))
        hard_stop_latched = False
        hard_stop_clear_since: Optional[float] = None
        control_recovery_next_probe_mono = 0.0
        control_recovery_error_count = 0
        control_recovery_last_error = ""
        consecutive_motion_ack_timeouts = 0
        last_live_sent_cmd = VelocityCommand(0.0, 0.0)
        next_motion_tx_mono = 0.0
        motion_tx_deferred = False
        motion_io_cmd = VelocityCommand(0.0, 0.0)
        motion_io_started_mono: float | None = None
        motion_io_abort_requested = False
        motion_io_abort_reason = ""
        motion_io_soft_timeout_count = 0
        motion_io_abort_count = 0
        visual_stop_started_mono: float | None = None
        visual_stop_last_result = ""
        visual_stop_reason = ""
        last_motion_dispatch_v_mps = 0.0
        last_motion_dispatch_w_rps = 0.0
        last_motion_dispatch_mono: float | None = None
        blocked_event_count = 0
        blocked_since_mono: Optional[float] = None
        no_visual_stop_sent = False
        robot_model_cfg = dict(cfg.get("robot_model", {}))
        chassis_head_m = float(robot_model_cfg.get("chassis_head_m", 0.4791))
        chassis_tail_m = float(robot_model_cfg.get("chassis_tail_m", 0.4791))
        chassis_width_m = float(robot_model_cfg.get("chassis_width_m", 0.593))
        wheel_radius_m = float(robot_model_cfg.get("wheel_radius_m", 0.075))
        track_width_m = float(robot_model_cfg.get("track_width_m", 0.469))
        reduction_ratio = float(robot_model_cfg.get("reduction_ratio", 15.0))

        narrow_cfg = dict(cfg.get("narrow_passage", {})) if isinstance(cfg.get("narrow_passage", {}), Mapping) else {}
        narrow_enabled = bool(narrow_cfg.get("enabled", True)) and dock_mode != "marker"
        narrow_turn_min_omega = max(0.005, float(narrow_cfg.get("turn_min_abs_omega_rps", 0.015)))
        narrow_turn_max_linear = max(0.0, float(narrow_cfg.get("turn_max_abs_linear_mps", 0.012)))
        narrow_corner_trigger_m = max(0.05, float(narrow_cfg.get("corner_trigger_clearance_m", 0.24)))
        narrow_corner_release_m = max(
            narrow_corner_trigger_m + 0.02,
            float(narrow_cfg.get("corner_release_clearance_m", 0.32)),
        )
        narrow_forward_min_m = max(0.25, float(narrow_cfg.get("forward_min_clearance_m", 0.38)))
        narrow_forward_side_margin_m = max(0.0, min(0.10, float(narrow_cfg.get("forward_corridor_side_margin_m", 0.02))))
        narrow_escape_forward_mps = max(0.005, min(0.05, float(narrow_cfg.get("escape_forward_mps", 0.025))))
        narrow_escape_min_distance_m = max(0.01, min(0.10, float(narrow_cfg.get("escape_min_distance_m", 0.04))))
        narrow_escape_min_clearance_gain_m = max(0.005, min(0.10, float(narrow_cfg.get("escape_min_clearance_gain_m", 0.02))))
        narrow_escape_max_distance_m = max(
            narrow_escape_min_distance_m,
            min(0.25, float(narrow_cfg.get("escape_max_distance_m", 0.12))),
        )
        narrow_escape_max_total_distance_m = max(
            narrow_escape_max_distance_m,
            min(0.60, float(narrow_cfg.get("escape_max_total_distance_m", 0.35))),
        )
        narrow_escape_max_attempts = max(1, min(8, int(narrow_cfg.get("escape_max_attempts", 5))))
        narrow_escape_max_time_s = max(0.5, min(6.0, float(narrow_cfg.get("escape_max_time_s", 3.0))))
        narrow_release_hold_s = max(0.0, min(1.0, float(narrow_cfg.get("release_hold_s", 0.20))))
        narrow_block_marker_hold_s = max(0.2, min(5.0, float(narrow_cfg.get("block_marker_hold_s", 1.5))))
        narrow_turn_memory_s = max(0.10, min(1.5, float(narrow_cfg.get("turn_memory_s", 0.65))))
        narrow_escape_active = False
        narrow_escape_turn_omega = 0.0
        narrow_escape_started_mono: float | None = None
        narrow_escape_start_map_pose: tuple[float, float, float] | None = None
        narrow_escape_start_sweep_clearance_m = math.inf
        narrow_escape_clear_since: float | None = None
        narrow_escape_zone = ""
        narrow_escape_attempt_count = 0
        narrow_escape_total_distance_m = 0.0
        narrow_escape_clearance_gain_m = 0.0
        narrow_last_turn_omega = 0.0
        narrow_last_turn_mono: float | None = None
        block_marker_x_m: float | None = None
        block_marker_y_m: float | None = None
        block_marker_zone = ""
        block_marker_updated_mono: float | None = None
        lidar_chassis = LidarChassisClearance()
        status_timeout_s = float(cfg.get("seer", {}).get("status_timeout_s", 1.5))
        state_disconnect_grace_s = max(
            0.0, min(1.25, float(cfg.get("seer", {}).get("state_disconnect_grace_s", 0.0)))
        )
        clear_hold_s = float(cfg.get("seer", {}).get("safety_clear_hold_s", 0.60))
        control_recovery_probe_timeout_s = max(0.25, min(1.5, float(cfg.get("seer", {}).get("control_recovery_probe_timeout_s", 0.90))))
        control_recovery_probe_interval_s = max(0.10, min(2.0, float(cfg.get("seer", {}).get("control_recovery_probe_interval_s", 0.25))))
        motion_command_hz = max(2.0, min(10.0, float(cfg.get("seer", {}).get("motion_command_hz", 5.0))))
        motion_tx_interval_s = 1.0 / motion_command_hz
        motion_duration_ms = max(
            int(math.ceil(1000.0 * motion_tx_interval_s * 2.0)),
            int(cfg.get("seer", {}).get("duration_ms", 450)),
        )
        motion_ack_timeout_s = max(0.15, min(1.0, float(cfg.get("seer", {}).get("motion_ack_timeout_s", 0.28))))
        motion_ack_state_confirm_extension_s = max(
            motion_ack_timeout_s,
            min(1.25, float(cfg.get("seer", {}).get("motion_ack_state_confirm_extension_s", 0.40))),
        )
        automatic_control_loss_grace_s = max(
            0.5,
            min(8.0, float(cfg.get("seer", {}).get("automatic_control_loss_grace_s", 6.0))),
        )
        max_consecutive_motion_ack_timeouts = max(
            1, int(cfg.get("seer", {}).get("max_consecutive_motion_ack_timeouts", 2))
        )
        max_control_recovery_errors = max(1, int(cfg.get("seer", {}).get("max_control_recovery_errors", 5)))

        stage_cfg = dict(cfg.get("manual_stage", {})) if isinstance(cfg.get("manual_stage", {}), Mapping) else {}
        manual_control_loss_grace_s = max(0.5, min(15.0, float(stage_cfg.get("control_loss_grace_s", 4.0))))
        last_control_transport_ok_mono = time.monotonic()
        manual_state_confirmed_count = 0
        if manual_stage:
            # 단계 시험도 축/각도 변화에 즉시 반응해야 하므로 CONTROL 명령은
            # SEER 포트의 0.1 s 최소 간격에 맞춰 최대 10 Hz로 유지한다. Wi-Fi에서
            # ACK만 유실된 경우에는 주기를 낮추거나 후퇴/재접근하지 않고, 신선한
            # STATE vx/w가 실제 명령 반영을 확인하는 동안 최신 명령 전송을 계속한다.
            # STATE stale/emergency/blocked는 기존 안전 경로에서 계속 fail-closed 한다.
            motion_command_hz = max(2.0, min(10.0, float(stage_cfg.get("control_motion_hz", 10.0))))
            motion_tx_interval_s = 1.0 / motion_command_hz
            motion_duration_ms = max(
                int(math.ceil(1000.0 * motion_tx_interval_s * 2.5)),
                int(stage_cfg.get("control_duration_ms", 450)),
            )
            motion_ack_timeout_s = max(
                0.15, min(0.80, float(stage_cfg.get("control_ack_timeout_s", 0.28)))
            )
        stage_yaw_speed_rps = math.radians(max(0.1, float(stage_cfg.get("yaw_speed_deg_s", 1.0))))
        stage_yaw_tolerance_rad = math.radians(max(0.05, float(stage_cfg.get("yaw_tolerance_deg", 0.30))))
        stage_yaw_window = max(3, min(15, int(stage_cfg.get("yaw_median_window", 7))))
        stage_yaw_history: deque[float] = deque(maxlen=stage_yaw_window)
        stage_straight_speed_mps = max(0.005, min(params.max_final_linear_mps, float(stage_cfg.get("straight_speed_mps", params.max_final_linear_mps))))
        stage_straight_stop_depth_m = max(0.20, float(stage_cfg.get("straight_stop_tag_depth_m", 0.50)))
        stage_straight_stop_tolerance_m = max(0.0, float(stage_cfg.get("straight_stop_tolerance_m", 0.03)))
        stage_straight_heading_kp = max(0.0, float(stage_cfg.get("straight_heading_kp", 0.80)))
        stage_straight_heading_deadband_rad = math.radians(max(0.0, float(stage_cfg.get("straight_heading_deadband_deg", 0.05))))
        stage_straight_heading_limit_rps = math.radians(max(0.05, float(stage_cfg.get("straight_heading_limit_deg_s", 0.35))))
        # A stage button can be pressed before RealSense/LiDAR/IMU have produced
        # a usable tag-axis pose.  This is not a recovery manoeuvre: keep the
        # robot stationary and give the sensors/tracker a finite acquisition
        # window before declaring the one-shot stage failed.
        stage_initial_pose_timeout_s = max(1.0, min(30.0, float(stage_cfg.get("initial_pose_timeout_s", 12.0))))
        # Once a stage has acquired a valid pose, a tiny RealSense/tag-axis
        # dropout must not terminate the one-shot test.  Keep the existing
        # API2010 watchdog command alive for a short grace window, then stop
        # in place and wait for the SAME pose to return.  This is deliberately
        # not a physical recovery manoeuvre: no reverse, re-approach or FOV
        # recovery is requested.
        stage_visual_command_hold_s = max(
            control_visual_grace_s,
            min(1.0, float(stage_cfg.get("visual_command_hold_s", 0.50))),
        )
        stage_visual_reacquire_timeout_s = max(
            stage_visual_command_hold_s + 0.10,
            min(10.0, float(stage_cfg.get("visual_reacquire_timeout_s", 3.0))),
        )
        stage_pose_wait_started_mono = time.monotonic()
        stage_pose_acquired_once = False
        stage_waiting_for_pose = bool(manual_stage)
        stage_pose_reacquiring = False
        stage_straight_anchor: tuple[float, float, float] | None = None
        stage_straight_heading_error_rad: float | None = None
        stage_straight_cross_track_m: float | None = None
        stage_straight_current_heading_rad: float | None = None
        stage_complete = False
        stage_complete_phase = ""
        stage_complete_message = ""

        while True:
            if live and int(getattr(vehicle, '_motor_recovery_epoch', 0)) != motor_recovery_epoch:
                raise RuntimeError('MOTOR_RECOVERY_STOP: 52135 감지로 현재 카메라 정렬 종료 · 새 요청 필요')
            camera_frame = await camera_thread_call(source.read)
            frame = camera_frame.color_bgr
            now = float(camera_frame.timestamp_s)
            if not first_frame_seen:
                first_frame_seen = True
                publish(
                    "starting",
                    "CAMERA_STREAMING",
                    "First RealSense frame received; tracker/control loop is active",
                    frame_width=int(frame.shape[1]),
                    frame_height=int(frame.shape[0]),
                    control_probe_response=control_probe_response,
                )
            camera_window_frames += 1
            mono_now = time.monotonic()
            # Per-frame narrow-passage telemetry defaults.  These are updated
            # below when an escape is active, but remain explicit zeros on
            # ordinary frames so CSV/video overlays never reuse stale values.
            narrow_escape_elapsed_s = 0.0
            narrow_escape_distance_m = 0.0
            camera_window_elapsed = mono_now - camera_window_started
            if camera_window_elapsed >= 1.0:
                camera_loop_hz = camera_window_frames / max(camera_window_elapsed, 1e-6)
                camera_window_started = mono_now
                camera_window_frames = 0

            if preview_task is not None and preview_task.done():
                try:
                    preview_result = preview_task.result()
                    preview_seq += 1
                    preview_window_completed += 1
                    preview_last_complete_mono = float(preview_result.get("completed_monotonic", mono_now))
                    preview_last_duration_ms = float(preview_result.get("duration_ms", 0.0))
                except Exception:
                    preview_drop_count += 1
                preview_task = None
            preview_window_elapsed = mono_now - preview_window_started
            if preview_window_elapsed >= 1.0:
                preview_fps_actual = preview_window_completed / max(preview_window_elapsed, 1e-6)
                preview_window_started = mono_now
                preview_window_completed = 0
            if not postdock_monitor and time.monotonic() - start_mono >= runtime_limit:
                final_phase = _phase_name(controller)
                final_message = f"runtime limit {runtime_limit:.1f}s reached"
                break
            dt = min(max(now - last_time, 0.01), 0.25)
            last_time = now
            last_v = float(getattr(vehicle, "_vx", last_v) or 0.0)
            last_w = float(getattr(vehicle, "_w", last_w) or 0.0)
            seer_map_pose, seer_localization_score = _seer_map_pose(vehicle)

            # Laser points are sampled asynchronously on the Adapter-owned STATE
            # connection.  The camera loop never waits for API 1009.
            if laser_task is not None and laser_task.done():
                try:
                    laser_result = laser_task.result()
                    laser_latency_ms = float(laser_result.get("latency_ms", 0.0))
                    laser_diagnostics = list(laser_result.get("diagnostics", []) or [])
                    raw_step_param = laser_result.get("laser_step_param")
                    try:
                        laser_step_param = None if raw_step_param is None else int(raw_step_param)
                    except (TypeError, ValueError):
                        laser_step_param = None
                    if bool(laser_result.get("ok", False)):
                        latest_laser_points = list(laser_result.get("points", []))
                        latest_laser_mono = mono_now
                        laser_last_error = ""
                        laser_source = str(laser_result.get("source", "-") or "-")
                        laser_schema = str(laser_result.get("schema", "-") or "-")
                        laser_attempts = list(laser_result.get("attempts", []) or [])
                        laser_poll_count += 1
                    else:
                        laser_last_error = str(laser_result.get("error", "laser request failed") or "laser request failed")
                        laser_source = str(laser_result.get("source", "-") or "-")
                        laser_schema = str(laser_result.get("schema", "-") or "-")
                        laser_attempts = list(laser_result.get("attempts", []) or [])
                        retry_after = float(laser_result.get("retry_after_s", lidar_failure_retry_s) or lidar_failure_retry_s)
                        laser_next_poll_mono = max(laser_next_poll_mono, mono_now + max(lidar_failure_retry_s, retry_after))
                except Exception as exc:
                    laser_last_error = f"{type(exc).__name__}: {exc}"
                laser_task = None
            if lidar_enabled and laser_task is None and mono_now >= laser_next_poll_mono:
                laser_task = asyncio.create_task(_request_laser_points(vehicle, step=lidar_step))
                laser_next_poll_mono = mono_now + lidar_poll_interval_s

            # IMU attitude (API 1014) is sampled independently from the camera
            # and LiDAR.  Its yaw zero is not assumed to equal the map zero; the
            # fusion uses relative yaw changes and SEER localization as the
            # absolute reference.
            if imu_task is not None and imu_task.done():
                try:
                    imu_result = imu_task.result()
                    imu_latency_ms = float(imu_result.get("latency_ms", 0.0))
                    imu_source = str(imu_result.get("source", "API1014") or "API1014")
                    imu_schema = str(imu_result.get("schema", "-") or "-")
                    if bool(imu_result.get("ok", False)) and isinstance(imu_result.get("attitude"), ImuAttitude):
                        latest_imu_attitude = imu_result["attitude"]
                        latest_imu_mono = mono_now
                        imu_last_error = ""
                        imu_poll_count += 1
                    else:
                        imu_last_error = str(imu_result.get("error", "IMU request failed") or "IMU request failed")
                        imu_next_poll_mono = max(imu_next_poll_mono, mono_now + imu_failure_retry_s)
                except Exception as exc:
                    imu_last_error = f"{type(exc).__name__}: {exc}"
                    imu_next_poll_mono = max(imu_next_poll_mono, mono_now + imu_failure_retry_s)
                imu_task = None
            if imu_enabled and imu_task is None and mono_now >= imu_next_poll_mono:
                imu_task = asyncio.create_task(_request_imu_attitude(vehicle))
                imu_next_poll_mono = mono_now + imu_poll_interval_s

            imu_age_s = None if latest_imu_mono is None else max(0.0, mono_now - latest_imu_mono)
            imu_fresh = bool(
                imu_enabled
                and latest_imu_attitude is not None
                and imu_age_s is not None
                and imu_age_s <= imu_max_age_s
            )
            fusion_map_pose = seer_map_pose
            imu_yaw_rate_rps = last_w
            imu_yaw_fusion_source = "SEER_W_FALLBACK"
            imu_yaw_diag = None
            if seer_map_pose is not None:
                imu_yaw_diag = imu_yaw_fusion.update(
                    seer_map_pose,
                    imu_yaw_rad=(latest_imu_attitude.yaw_rad if imu_fresh and latest_imu_attitude is not None else None),
                    imu_sample_mono=(latest_imu_mono if imu_fresh else None),
                    imu_fresh=imu_fresh,
                )
                fusion_map_pose = (seer_map_pose[0], seer_map_pose[1], imu_yaw_diag.fused_yaw_rad)
                if imu_fresh:
                    imu_yaw_fusion_source = str(imu_yaw_diag.source)
                    # API 1014 provides attitude, not a raw gyro rate.  Its yaw
                    # derivative is therefore blended with SEER's measured w.
                    # As an IMU sample ages between polls, progressively hand
                    # angular-rate authority back to SEER rather than holding a
                    # stale derivative for the whole IMU polling interval.
                    if bool(imu_yaw_diag.used_imu_delta) and imu_age_s is not None:
                        freshness = max(0.0, min(1.0, 1.0 - (imu_age_s / max(imu_max_age_s, 1e-6))))
                        imu_weight = imu_yaw_rate_weight * freshness
                        imu_yaw_rate_rps = (
                            imu_weight * float(imu_yaw_diag.yaw_rate_rps)
                            + (1.0 - imu_weight) * last_w
                        )
                        imu_yaw_fusion_source += "+SEER_W_BLEND"
                    else:
                        # First/re-anchored IMU sample has no valid derivative.
                        imu_yaw_rate_rps = last_w
                        imu_yaw_fusion_source += "+SEER_W_BOOTSTRAP"

            # Switch PREVIEW reference and estimator together before this frame
            # can be used for a new teaching sample.
            if not live and not postdock_monitor and mono_now-last_target_refresh_mono >= 0.20:
                last_target_refresh_mono = mono_now
                try:
                    selected = preview_choice.poll() if preview_choice is not None else None
                    if selected is not None and selected != marker_target_mode:
                        marker_target_mode = selected
                        use_border = selected in MARKER_BORDER_TARGET_MODES
                        if use_border != border_pose_enabled:
                            border_pose_enabled = use_border
                            detector.border_line_refinement = use_border
                            detector.reset_tracking()
                        marker_capture_history.clear()
                        marker_corner_history.clear()
                        last_preview_write = 0.0
                    taught_target = load_marker_target(
                        marker_target_path(status_path.parent, dock_mode=marker_target_mode), robot_ip=robot_ip,
                        tag_id=int(cfg.get("tag_id", 4)))
                except (OSError, ValueError, TypeError):
                    taught_target = None
            raw_detection = await asyncio.to_thread(detector.detect, frame)
            detection: Optional[TagDetection] = raw_detection
            note = ("PnP 원본 코너 재계산 복구"
                    if getattr(raw_detection, "pose_source", "") == "RAW_CORNERS_RECOVERY"
                    and raw_detection.reprojection_error_px <= _motion_reprojection_limit(cfg, dock_mode, marker_target_mode)
                    else "")
            tag_depth_m: Optional[float] = None
            reprojection_rejected = False
            depth_only_rejected = False
            # Small, distant ArUco squares may give ~2-3px reprojection
            # residual even though their translation can be tracked with a
            # rolling window. Extend only marker-mode *far-field tracking*
            # acceptance. Mode 3 consistently allows up to 3px, including the
            # near-field motion input; other modes retain their strict limit.
            strict_reprojection_limit = _motion_reprojection_limit(cfg, dock_mode, marker_target_mode)
            marker_far_reprojection_limit = max(strict_reprojection_limit, 3.0)
            candidate_z = (float(detection.t_camera_marker[2, 3]) if detection is not None else float("nan"))
            far_marker_candidate = (dock_mode == "marker" and math.isfinite(candidate_z)
                                    and candidate_z > 0.540)
            tracking_reprojection_limit = (marker_far_reprojection_limit
                                           if far_marker_candidate else strict_reprojection_limit)
            if (detection is not None
                    and detection.reprojection_error_px > tracking_reprojection_limit):
                note = f"reprojection rejected {detection.reprojection_error_px:.2f}px"
                reprojection_rejected = True
                detection = None
            if detection is not None and depth_enabled and dock_mode != "marker":
                depth_ok, tag_depth_m, depth_note = _validate_depth(detection, camera_frame.depth_m, depth_cfg)
                if not depth_ok:
                    # Do not permanently discard a geometrically good RGB tag
                    # here.  A valid LiDAR wall fit later in this frame supplies
                    # the metric distance/axis independently of RealSense depth.
                    note = depth_note
                    depth_only_rejected = True
                    detection = None
            if detection is not None:
                safety.mark_tag(now)
                if not detection.angle_reliable:
                    note = f"axis angle unreliable: {detection.angle_reliability_reason}"

            clearance_m = depth_clearance_in_roi(
                camera_frame.depth_m if depth_enabled else None,
                depth_cfg.get("obstacle_roi", [0.30, 0.70, 0.55, 0.95]),
                percentile=float(depth_cfg.get("obstacle_percentile", 5.0)),
                min_valid_m=float(depth_cfg.get("min_valid_m", 0.12)),
                max_valid_m=float(depth_cfg.get("max_valid_m", 6.0)),
            )
            marker_guard_clearance_m = _application_depth_roi_clearance(clearance_m, dock_mode)
            # Build a metric wall-plane pose from aligned RealSense depth whenever
            # possible.  The fixed AprilTag gives a precise image-space centre;
            # the larger surrounding wall patch gives a much longer baseline for
            # yaw than the 40-mm square alone.
            rgbd_pose: RgbdWallPose | None = None
            if (
                raw_detection is not None
                and depth_enabled
                and bool(tracking_cfg.get("rgbd_wall_pose_enabled", True))
            ):
                rgbd_pose = estimate_rgbd_wall_pose(
                    camera_frame.depth_m,
                    raw_detection.corners_px,
                    source.camera_matrix,
                    t_b_c,
                    min_valid_m=float(depth_cfg.get("min_valid_m", 0.12)),
                    max_valid_m=float(depth_cfg.get("max_valid_m", 6.0)),
                    roi_scale=float(tracking_cfg.get("rgbd_wall_roi_scale", 4.0)),
                    min_roi_half_px=int(tracking_cfg.get("rgbd_wall_min_roi_half_px", 24)),
                    max_roi_half_px=int(tracking_cfg.get("rgbd_wall_max_roi_half_px", 180)),
                    sample_step_px=int(tracking_cfg.get("rgbd_wall_sample_step_px", 3)),
                    depth_band_m=float(tracking_cfg.get("rgbd_wall_depth_band_m", 0.06)),
                    depth_band_ratio=float(tracking_cfg.get("rgbd_wall_depth_band_ratio", 0.04)),
                    min_points=int(tracking_cfg.get("rgbd_wall_min_points", 80)),
                    min_inlier_ratio=float(tracking_cfg.get("rgbd_wall_min_inlier_ratio", 0.45)),
                    max_plane_rms_m=float(tracking_cfg.get("rgbd_wall_max_plane_rms_m", 0.010)),
                    min_horizontal_span_m=float(tracking_cfg.get("rgbd_wall_min_horizontal_span_m", 0.055)),
                )
                if rgbd_pose is not None and detection is not None and not detection.angle_reliable:
                    note = "PnP angle unreliable; RGB-D wall axis valid"

            # Depth-independent wall pose: SEER API 1009 laser points define the
            # wall line while the RGB tag centre defines the exact point on that
            # line.  This remains valid when RealSense depth jumps at close range.
            lidar_pose: LidarTagPose | None = None
            laser_age_s = None if latest_laser_mono is None else max(0.0, mono_now - latest_laser_mono)
            lidar_fresh_for_clearance = bool(
                lidar_enabled
                and latest_laser_points
                and laser_age_s is not None
                and laser_age_s <= lidar_max_age_s
                and seer_map_pose is not None
            )
            lidar_chassis = (
                _lidar_chassis_clearance(
                    latest_laser_points,
                    seer_map_pose,
                    chassis_head_m=chassis_head_m,
                    chassis_tail_m=chassis_tail_m,
                    chassis_width_m=chassis_width_m,
                    forward_side_margin_m=narrow_forward_side_margin_m,
                )
                if lidar_fresh_for_clearance
                else LidarChassisClearance()
            )
            localization_ok = bool(
                seer_map_pose is not None
                and (seer_localization_score is None or seer_localization_score >= min_localization_score)
            )
            if (
                lidar_enabled
                and raw_detection is not None
                and localization_ok
                and latest_laser_points
                and laser_age_s is not None
                and laser_age_s <= lidar_max_age_s
            ):
                lidar_pose = estimate_lidar_tag_pose(
                    latest_laser_points,
                    robot_map_pose=seer_map_pose,
                    corners_px=raw_detection.corners_px,
                    camera_matrix=source.camera_matrix,
                    t_base_camera=t_b_c,
                    min_range_m=float(lidar_cfg.get("min_range_m", 0.12)),
                    max_range_m=float(lidar_cfg.get("max_range_m", 4.0)),
                    sector_half_angle_deg=float(lidar_cfg.get("sector_half_angle_deg", 38.0)),
                    sector_lateral_pad_m=float(lidar_cfg.get("sector_lateral_pad_m", 0.45)),
                    ransac_threshold_m=float(lidar_cfg.get("ransac_threshold_m", 0.018)),
                    ransac_iterations=int(lidar_cfg.get("ransac_iterations", 90)),
                    min_points=int(lidar_cfg.get("min_points", 18)),
                    min_inlier_ratio=float(lidar_cfg.get("min_inlier_ratio", 0.35)),
                    min_wall_span_m=float(lidar_cfg.get("min_wall_span_m", 0.22)),
                    max_wall_rms_m=float(lidar_cfg.get("max_wall_rms_m", 0.025)),
                    min_ray_wall_sin=float(lidar_cfg.get("min_ray_wall_sin", 0.18)),
                )

            if lidar_pose is not None and depth_only_rejected and not reprojection_rejected and raw_detection is not None:
                detection = raw_detection
                safety.mark_tag(now)
                note = (
                    f"{note}; LiDAR wall pose valid -> RealSense tag-depth mismatch ignored for motion pose"
                    if note else
                    "LiDAR wall pose valid -> RealSense tag-depth mismatch ignored for motion pose"
                )

            # Display values come from the best camera measurement even when
            # motion control rejects the frame.  RGB-D wall geometry is preferred
            # over PnP, while PnP remains visible as a diagnostic fallback.
            display_metrics = _camera_display_metrics(
                raw_detection,
                camera_frame.depth_m if depth_enabled else None,
                source=source,
                t_base_camera=t_b_c,
                t_marker_dock=t_m_d,
                cfg=cfg,
                depth_cfg=depth_cfg,
                rgbd_pose=rgbd_pose,
            )
            # Consistent teach-and-repeat optical pose: ArUco PnP for X/Y/Z
            # AND the horizontal face angle. This is independent of RealSense
            # depth noise, and uses the *rotated* RGB detector frame.
            marker_measurement = measurement_from_pnp(
                raw_detection, max_reprojection_error_px=strict_reprojection_limit
            )
            if mode3_dz_producer:
                # Publish the current raw optical frame before any display HOLD
                # or PASS logic. The charging endpoint can lie beyond old PASS.
                from .marker_charge_observer import publish_mode3_dz_frame
                publish_mode3_dz_frame(
                    vehicle, action_id=action_id, producer_id=session_id,
                    target=taught_target, measurement=marker_measurement,
                    detection=raw_detection, frame_shape=frame.shape,
                    updated_at_mono=mono_now,
                )
            # A visible but small marker may yield valid PnP X/Z while its
            # face angle fails the 32-px precision gate. Expose provisional
            # yaw and X/Z to the operator; never use it for terminal success.
            marker_tracking_measurement = measurement_from_pnp(
                raw_detection,
                max_reprojection_error_px=(tracking_reprojection_limit if dock_mode == "marker"
                                          else strict_reprojection_limit),
                allow_unreliable_angle=True,
            )
            # Always use the optical pose for the marker-mode tracking loop.
            # Distance and measured angle quality choose coarse or fine gains
            # in PnpCreepStabilizer, NOT an initial-distance launch gate.
            marker_control_input = (
                marker_tracking_measurement if dock_mode == "marker" else marker_measurement
            )
            marker_control_measurement = (
                marker_control_filter.update(mono_now, marker_control_input)
                if dock_mode == "marker" else marker_measurement
            )
            # Marker uses geometrically valid PnP for tag tracking, independent
            # of RealSense depth disagreement. SEER blocked/e-stop/motor and
            # tag watchdog checks still apply.
            if dock_mode == "marker" and depth_only_rejected and marker_measurement is not None:
                detection = raw_detection
                safety.mark_tag(now)
                note = "marker PnP pose valid; depth discrepancy excluded from marker target"

            # Preserve depth-derived pose only as diagnostics.  LiDAR+RGB is the
            # preferred human-facing absolute pose when available.
            display_metrics["rgbd_axis_distance_m"] = (None if rgbd_pose is None else float(rgbd_pose.x_m))
            display_metrics["rgbd_axis_error_m"] = (None if rgbd_pose is None else float(rgbd_pose.y_m))
            display_metrics["rgbd_yaw_error_deg"] = (None if rgbd_pose is None else math.degrees(float(rgbd_pose.yaw_rad)))
            if mode3_camera_only and display_metrics.get("pnp_axis_distance_m") is not None:
                display_metrics["axis_distance_m"] = display_metrics["pnp_axis_distance_m"]
                display_metrics["axis_error_m"] = display_metrics["pnp_axis_error_m"]
                display_metrics["yaw_error_deg"] = display_metrics["pnp_yaw_error_deg"]
                display_metrics["pose_measurement_source"] = "PNP_RGB_ONLY"
                display_metrics["display_pose_source"] = "PNP_RGB_ONLY (display; marker gate is separate)"
            if lidar_pose is not None:
                display_metrics["axis_distance_m"] = float(lidar_pose.x_m)
                display_metrics["axis_error_m"] = float(lidar_pose.y_m)
                display_metrics["yaw_error_deg"] = math.degrees(float(lidar_pose.yaw_rad))
                display_metrics["pose_measurement_source"] = "LIDAR_WALL+RGB_CENTER"
                display_metrics["pose_measurement_confidence"] = float(lidar_pose.confidence)
                display_metrics["pose_position_sigma_m"] = max(0.003, float(lidar_pose.wall_rms_m) * 1.5)
                display_metrics["pose_yaw_sigma_deg"] = float(np.clip(math.degrees(math.atan2(max(lidar_pose.wall_rms_m, 1e-4), max(lidar_pose.wall_span_m, 1e-3))), 0.15, 3.0))
                display_metrics["lidar_wall_distance_m"] = float(lidar_pose.wall_distance_m)
                display_metrics["lidar_wall_rms_mm"] = 1000.0 * float(lidar_pose.wall_rms_m)
                display_metrics["lidar_wall_inlier_ratio"] = float(lidar_pose.inlier_ratio)
                display_metrics["lidar_wall_inliers"] = int(lidar_pose.inlier_count)
                display_metrics["lidar_wall_span_m"] = float(lidar_pose.wall_span_m)
                display_metrics["lidar_tag_ray_range_m"] = float(lidar_pose.tag_intersection_range_m)
            else:
                display_metrics["lidar_wall_distance_m"] = None
                display_metrics["lidar_wall_rms_mm"] = None
                display_metrics["lidar_wall_inlier_ratio"] = None
                display_metrics["lidar_wall_inliers"] = None
                display_metrics["lidar_wall_span_m"] = None
                display_metrics["lidar_tag_ray_range_m"] = None
            display_held = False
            display_age_ms: float | None = None
            if raw_detection is not None:
                # Preserve raw planar geometry for diagnostics, but present a
                # camera-only temporally stabilised pose to humans.  Planar PnP
                # yaw can jump from sub-pixel corner noise even when the AMR is
                # stationary, especially at close range.
                raw_axis_x = display_metrics.get("axis_distance_m")
                raw_axis_y = display_metrics.get("axis_error_m")
                raw_axis_yaw = display_metrics.get("yaw_error_deg")
                display_metrics["axis_distance_raw_m"] = raw_axis_x
                display_metrics["axis_error_raw_m"] = raw_axis_y
                display_metrics["yaw_error_raw_deg"] = raw_axis_yaw
                display_age_ms = 0.0
            elif (
                last_display_metrics is not None
                and last_display_seen_mono is not None
                and mono_now - last_display_seen_mono <= display_hold_s
            ):
                # Do not blink all geometry cells to '-' on one or two detector
                # misses.  The values are explicitly marked HOLD in the WebUI;
                # motion control never uses these held display-only samples.
                display_metrics = dict(last_display_metrics)
                display_held = True
                display_age_ms = 1000.0 * max(0.0, mono_now - last_display_seen_mono)
            measured: Optional[DockState] = None
            measurement_covariance: np.ndarray | None = None
            measurement_source = "-"
            measurement_confidence = 0.0
            coarse_axis_state: Optional[DockState] = None
            coarse_base_distance_m: Optional[float] = None
            pose_detection = raw_detection
            if pose_detection is not None:
                t_b_m = t_b_c @ pose_detection.t_camera_marker
                coarse_base_distance_m = float(np.linalg.norm(t_b_m[:2, 3]))

                # Pose priority deliberately avoids RealSense depth by default:
                # LiDAR wall + RGB tag centre -> RGB PnP -> optional RGB-D fallback.
                coarse_sample: tuple[float, float, float] | None = None
                if lidar_pose is not None:
                    coarse_sample = (float(lidar_pose.x_m), float(lidar_pose.y_m), float(lidar_pose.yaw_rad))
                elif pose_detection.marker_side_px >= coarse_axis_min_side_px:
                    try:
                        coarse_sample = base_pose_from_marker_center_axis(t_b_c, pose_detection.t_camera_marker)
                    except (ValueError, FloatingPointError):
                        coarse_sample = None
                elif use_rgbd_for_pose_fusion and rgbd_pose is not None:
                    coarse_sample = (float(rgbd_pose.x_m), float(rgbd_pose.y_m), float(rgbd_pose.yaw_rad))

                if coarse_sample is not None:
                    coarse_axis_history.append(coarse_sample)
                    if len(coarse_axis_history) >= 3:
                        samples = np.asarray(list(coarse_axis_history), dtype=float)
                        yaw_ref = float(samples[-1, 2])
                        yaw_unwrapped = np.asarray(
                            [yaw_ref + wrap_angle(float(v) - yaw_ref) for v in samples[:, 2]],
                            dtype=float,
                        )
                        coarse_axis_state = DockState(
                            float(np.median(samples[:, 0])),
                            float(np.median(samples[:, 1])),
                            wrap_angle(float(np.median(yaw_unwrapped))),
                            last_v,
                            imu_yaw_rate_rps,
                        )
                else:
                    coarse_axis_history.clear()

                if lidar_pose is not None:
                    measured = DockState(
                        float(lidar_pose.x_m), float(lidar_pose.y_m), float(lidar_pose.yaw_rad), last_v, imu_yaw_rate_rps
                    )
                    pos_sigma = max(0.004, 1.8 * float(lidar_pose.wall_rms_m))
                    yaw_sigma = math.radians(float(np.clip(
                        math.degrees(math.atan2(max(lidar_pose.wall_rms_m, 1e-4), max(lidar_pose.wall_span_m, 1e-3))),
                        0.18,
                        2.5,
                    )))
                    measurement_covariance = np.diag([pos_sigma**2, pos_sigma**2, yaw_sigma**2])
                    measurement_source = "LIDAR_WALL+RGB_CENTER"
                    measurement_confidence = float(lidar_pose.confidence)
                elif pose_detection.angle_reliable:
                    try:
                        x, y, yaw = base_pose_from_marker_center_axis(t_b_c, pose_detection.t_camera_marker)
                        measured = DockState(x, y, yaw, last_v, imu_yaw_rate_rps)
                        side = max(1.0, float(pose_detection.marker_side_px))
                        distance_scale = max(1.0, float(measured.x))
                        pos_sigma = max(0.004, 0.0040 * distance_scale)
                        yaw_sigma_deg = float(np.clip(100.0 / side, 0.45, 7.0))
                        measurement_covariance = np.diag(
                            [pos_sigma**2, pos_sigma**2, math.radians(yaw_sigma_deg) ** 2]
                        )
                        measurement_source = "PNP_RGB_ONLY"
                        measurement_confidence = float(np.clip(side / 90.0, 0.18, 0.78))
                    except (ValueError, FloatingPointError):
                        measured = None
                elif use_rgbd_for_pose_fusion and rgbd_pose is not None:
                    measured = DockState(
                        float(rgbd_pose.x_m), float(rgbd_pose.y_m), float(rgbd_pose.yaw_rad), last_v, imu_yaw_rate_rps
                    )
                    pos_sigma = max(0.008, float(rgbd_pose.position_sigma_m) * 1.8)
                    yaw_sigma = max(math.radians(0.7), float(rgbd_pose.yaw_sigma_rad) * 1.8)
                    measurement_covariance = np.diag([pos_sigma**2, pos_sigma**2, yaw_sigma**2])
                    measurement_source = "RGBD_OPTIONAL_FALLBACK"
                    measurement_confidence = 0.45 * float(rgbd_pose.confidence)

                # Legacy EKF remains as a fallback when SEER localization cannot
                # be trusted/anchored.  It uses SEER vx/w for temporal prediction.
                if not mode3_camera_only and measured is not None and measurement_covariance is not None:
                    if estimator is None or not estimator_pose_reliable:
                        estimator = PlanarDockEKF(measured)
                        estimator_pose_reliable = True
                    else:
                        estimator.predict(last_v, imu_yaw_rate_rps, dt)
                        accepted = estimator.update_tag(
                            measured,
                            measurement_covariance,
                            gate_sigma=4.8 if measurement_source == "LIDAR_WALL+RGB_CENTER" else 4.0,
                        )
                        if not accepted:
                            note = f"{measurement_source} EKF innovation rejected"
                elif not mode3_camera_only and estimator is not None and estimator_pose_reliable:
                    estimator.predict(last_v, imu_yaw_rate_rps, dt)
            elif not mode3_camera_only and estimator is not None and estimator_pose_reliable:
                coarse_axis_history.clear()
                estimator.predict(last_v, imu_yaw_rate_rps, dt)
            else:
                coarse_axis_history.clear()

            # Establish one immutable dock axis in the SEER map frame from a
            # short stationary window of LiDAR-wall + RGB-tag-centre samples.
            # After this lock, camera/LiDAR measurements are diagnostics only:
            # centreline/yaw are propagated by SEER x/y plus relative IMU yaw.
            if (
                world_axis_lock_enabled
                and not world_axis_locked
                and localization_ok
                and fusion_map_pose is not None
                and measured is not None
                and measurement_source == "LIDAR_WALL+RGB_CENTER"
            ):
                candidate_anchor = SeerTagRelativeFusion.anchor_pose_from_measurement(
                    fusion_map_pose, measured
                )
                world_axis_lock_candidates.append(candidate_anchor)
                stable_anchor = _stable_world_axis_anchor(
                    world_axis_lock_candidates,
                    required_samples=world_axis_lock_required_samples,
                    max_position_spread_m=world_axis_lock_max_position_spread_m,
                    max_yaw_spread_rad=world_axis_lock_max_yaw_spread_rad,
                )
                if stable_anchor is not None:
                    tag_localization_fusion.restore_anchor_pose(stable_anchor, frozen=True)
                    world_axis_locked = True
                    world_axis_lock_sample_count = world_axis_lock_required_samples
                    world_axis_lock_source = (
                        f"LIDAR_WALL+RGB_CENTER median({world_axis_lock_required_samples}) + SEER/IMU"
                    )
                    world_axis_lock_saved_at = time.time()
                    _save_world_axis_lock(
                        world_axis_lock_file,
                        anchor_pose=stable_anchor,
                        robot_ip=str(getattr(vehicle, "robot_ip", "") or ""),
                        source=world_axis_lock_source,
                        sample_count=world_axis_lock_required_samples,
                    )
                    note = (
                        f"{note}; WORLD AXIS LOCKED" if note else "WORLD AXIS LOCKED"
                    )

            # Rebuild the post-yaw axis through the same path as the initial
            # world-axis lock.  Once yaw verification has completed, each valid
            # LIDAR_WALL + RGB/AprilTag-centre measurement contributes an anchor
            # candidate exactly as it does during the initial lock.  Camera-X is
            # not a trigger here; this phase exists solely to replace the initial
            # oblique-view axis with a new post-yaw axis before final approach.
            if (
                world_axis_lock_enabled
                and world_axis_locked
                and world_axis_refresh_enabled
                and not manual_stage
                and world_axis_refresh_count < world_axis_refresh_max_count
                and getattr(controller, "phase", None) == DockPhase.POST_YAW_AXIS_REFRESH
                and localization_ok
                and fusion_map_pose is not None
                and measured is not None
                and measurement_source == "LIDAR_WALL+RGB_CENTER"
            ):
                refresh_candidate = SeerTagRelativeFusion.anchor_pose_from_measurement(
                    fusion_map_pose, measured
                )
                world_axis_refresh_candidates.append(refresh_candidate)

            ekf_fused = estimator.state(last_v, imu_yaw_rate_rps) if estimator is not None and estimator_pose_reliable else None
            localization_fused: DockState | None = None
            localization_diag = None
            if not mode3_camera_only and localization_ok and fusion_map_pose is not None:
                localization_fused, localization_diag = tag_localization_fusion.update(
                    fusion_map_pose,
                    measured,
                    measurement_confidence=measurement_confidence,
                    measurement_source=measurement_source,
                    v=last_v,
                    w=imu_yaw_rate_rps,
                )
            fused = localization_fused if localization_fused is not None else ekf_fused

            # The Top View and human-facing table should show the same fused pose
            # that the controller actually reasons about.  Keep raw camera/PnP
            # diagnostics in their own fields, but do not draw the AMR from a
            # noisier one-frame pose when a fused tag-relative estimate exists.
            if fused is not None:
                if display_metrics.get("axis_distance_m") is not None:
                    display_metrics["axis_distance_measurement_m"] = display_metrics.get("axis_distance_m")
                    display_metrics["axis_error_measurement_m"] = display_metrics.get("axis_error_m")
                    display_metrics["yaw_error_measurement_deg"] = display_metrics.get("yaw_error_deg")
                display_metrics["axis_distance_m"] = float(fused.x)
                display_metrics["axis_error_m"] = float(fused.y)
                display_metrics["yaw_error_deg"] = math.degrees(float(fused.yaw))
                if localization_fused is not None and localization_diag is not None:
                    display_metrics["display_pose_source"] = str(localization_diag.source)
                    display_metrics["fusion_innovation_position_m"] = localization_diag.innovation_position_m
                    display_metrics["fusion_innovation_yaw_deg"] = localization_diag.innovation_yaw_deg
                    display_metrics["fusion_correction_accepted"] = bool(localization_diag.accepted_correction)
                elif lidar_pose is not None:
                    display_metrics["display_pose_source"] = "EKF LIDAR+RGB + SEER v + IMU yaw"
                elif measurement_source == "PNP_RGB_ONLY":
                    display_metrics["display_pose_source"] = "EKF RGB PNP + SEER v + IMU yaw"
                elif use_rgbd_for_pose_fusion and rgbd_pose is not None:
                    display_metrics["display_pose_source"] = "EKF RGBD FALLBACK + SEER v + IMU yaw"
                else:
                    display_metrics["display_pose_source"] = "SEER ODOM PREDICT / HOLD"

            # IMPORTANT: apply the human-facing filter *after* the final fused
            # pose is selected.  Older builds filtered the camera pose first and
            # then overwrote it with EKF/SEER/IMU, so Top View still jittered.
            final_display_x = display_metrics.get("axis_distance_m")
            final_display_y = display_metrics.get("axis_error_m")
            final_display_yaw = display_metrics.get("yaw_error_deg")
            if None not in (final_display_x, final_display_y, final_display_yaw):
                display_moving = abs(last_v) > 0.008 or abs(imu_yaw_rate_rps) > 0.012
                stable_x, stable_y, stable_yaw = display_pose_filter.update(
                    float(final_display_x),
                    float(final_display_y),
                    float(final_display_yaw),
                    moving=display_moving,
                )
                display_metrics["axis_distance_m"] = stable_x
                display_metrics["axis_error_m"] = stable_y
                display_metrics["yaw_error_deg"] = stable_yaw
                if raw_detection is not None or fused is not None:
                    last_display_metrics = dict(display_metrics)
                    last_display_seen_mono = mono_now
                    display_age_ms = 0.0
            elif raw_detection is None and fused is None and not display_held:
                display_pose_filter.reset()

            visual: Optional[VisualDockObservation] = None
            current_fov_margin = float("-inf")
            fov_predicted_margin_px: Optional[float] = None
            fov_guard_reason = ""
            if detection is not None:
                current_fov_margin = image_margin_px(detection.corners_px, frame.shape[1], frame.shape[0])
                center = np.mean(detection.corners_px, axis=0)
                control_distance = fused.x if fused is not None else (coarse_axis_state.x if coarse_axis_state is not None else float(coarse_base_distance_m or detection.t_camera_marker[2, 3]))
                try:
                    target_visual = visual_target_for_base_distance(t_b_c, t_m_d, source.camera_matrix, control_distance)
                    target_du_px = target_visual.du_px
                    target_pitch_rad = target_visual.pitch_rad
                    if (taught_target is not None and marker_measurement is not None
                            and marker_measurement["z_m"] <= float(taught_target["z_m"]) + 0.12):
                        # Near target, steer relative to the taught camera X
                        # rather than an assumed zero/nominal camera optical ray.
                        target_du_px = (
                            float(source.camera_matrix[0, 0])
                            * float(taught_target["x_m"])
                            / max(0.12, marker_measurement["z_m"])
                        )
                except ValueError:
                    target_du_px = 0.0
                    target_pitch_rad = 0.0
                visual = VisualDockObservation(
                    base_distance_m=control_distance,
                    goal_distance_m=params.goal_standoff_m,
                    du_px=float(center[0] - source.camera_matrix[0, 2]),
                    target_du_px=target_du_px,
                    marker_pitch_rad=math.radians(detection.marker_pitch_deg),
                    target_pitch_rad=target_pitch_rad,
                    fx_px=float(source.camera_matrix[0, 0]),
                    tag_depth_m=float(display_metrics.get("tag_depth_m")) if display_metrics.get("tag_depth_m") is not None else (float(rgbd_pose.tag_center_camera_m[2]) if rgbd_pose is not None else float(detection.t_camera_marker[2, 3])),
                    wall_distance_m=(
                        None if display_metrics.get("lidar_wall_distance_m") is None
                        else float(display_metrics.get("lidar_wall_distance_m"))
                    ),
                    v=fused.v if fused is not None else last_v,
                    omega=fused.omega if fused is not None else imu_yaw_rate_rps,
                    visible=True,
                    angle_reliable=bool(lidar_pose is not None or rgbd_pose is not None or detection.angle_reliable),
                    fov_margin_normalized=float(np.clip(2.0 * current_fov_margin / max(1.0, 0.5 * min(frame.shape[:2])) - 1.0, -1.0, 1.0)),
                    fused_lateral_m=fused.y if fused is not None else None,
                    fused_yaw_rad=fused.yaw if fused is not None else None,
                    coarse_lateral_m=coarse_axis_state.y if coarse_axis_state is not None else None,
                    coarse_yaw_rad=coarse_axis_state.yaw if coarse_axis_state is not None else None,
                )

            # A visual-loss API2000 stop is intentionally dispatched as a
            # background task.  Poll completion without awaiting it so a slow
            # CONTROL close/reconnect can never freeze RealSense/AprilTag
            # acquisition.  This preserves fail-closed motion while allowing
            # the camera to reacquire the tag immediately.
            if visual_stop_task is not None and visual_stop_task.done():
                try:
                    visual_stop_last_result = str(visual_stop_task.result())
                except (asyncio.CancelledError, Exception) as exc:
                    visual_stop_last_result = f"background visual stop error: {type(exc).__name__}: {exc}"
                visual_stop_task = None
                visual_stop_started_mono = None
                next_motion_tx_mono = 0.0
                if (visual_stop_reason == "near_speed_preempt"
                        and not visual_stop_last_result.startswith((
                            "API 2000 open-loop stop confirmed", "API 2010 zero fallback confirmed"))):
                    raise RuntimeError(f"mode3 near approach stop failed: {visual_stop_last_result}")
                visual_stop_reason = ""

            mode5_feedback_ready = bool(two_stage_guard()) if mode5_final else True
            target_cmd = VelocityCommand(0.0, 0.0)
            sent_cmd = VelocityCommand(0.0, 0.0)
            if visual is not None:
                if visual_stop_task is None:
                    no_visual_stop_sent = False
                last_visual_valid_mono = time.monotonic()
                if manual_stage:
                    stage_pose_acquired_once = True
                    stage_waiting_for_pose = False
                    stage_pose_reacquiring = False
                if dock_mode == "marker" and postdock_monitor:
                    # Observation-only after mode 3 PASS: never issue marker motion.
                    requested = VelocityCommand(0.0, 0.0)
                    note = "CAMERA_DOCKING_COMPLETE / OBSERVING (NO MOTION)"
                elif dock_mode == "marker":
                    # Raw depth overshoot must never be hidden by median lag.
                    if (marker_measurement is not None and taught_target is not None
                            and marker_measurement["z_m"] < float(taught_target["z_m"])-float(taught_target["z_tolerance_m"])):
                        raise RuntimeError("marker docking refused motion: RAW_TARGET_DEPTH_OVERSHOOT")
                    # This rolling PnP median only drives steering. The
                    # stationary verification window collects its own frames.
                    latched_measurement = marker_yaw_latch.prepare(
                        taught_target, marker_control_measurement)
                    proposal = propose_marker_creep(
                        taught_target, latched_measurement,
                        x_steering_sign=marker_x_sign,
                        yaw_steering_sign=marker_yaw_sign,
                        marker_target_mode=marker_target_mode,
                    )
                    marker_yaw_latch.observe(proposal)
                    marker_last_proposal = proposal
                    requested = VelocityCommand(proposal.v_mps, proposal.w_rps)
                    if (verify_tight_pose and precision_stop_started is None
                            and marker_measurement is not None and marker_control_measurement is not None):
                        target_z = float(taught_target['z_m'])
                        z_tolerance = float(taught_target['z_tolerance_m'])
                        # The raw frame may lead the median by a fraction of a mm.
                        # Require both to be near depth before committing to the stop.
                        if (marker_measurement['z_m'] - target_z <= z_tolerance + 1e-12
                                and marker_control_measurement['z_m'] - target_z <= z_tolerance + .0002):
                            precision_stop_started = mono_now
                            alignment_pose_window.frames.clear()
                            smoother.reset()
                    if precision_stop_started is not None:
                        requested = VelocityCommand(0.0, 0.0)
                    if mode5_final:
                        from .two_stage_docking import limit_command
                        requested = limit_command(requested, mode5_speed_cap, ready=mode5_feedback_ready)
                    if marker_near_speed_guard is not None:
                        marker_near_speed_guard.observe(marker_control_measurement)
                        requested = VelocityCommand(
                            marker_near_speed_guard.limit_speed(requested.v), requested.omega)
                    if (marker_measurement is not None and taught_target is not None
                            and evaluate_marker_target(
                                taught_target,
                                x_m=marker_measurement["x_m"],
                                z_m=marker_measurement["z_m"],
                                yaw_deg=marker_measurement["yaw_deg"],
                                tag_valid=bool(detection is not None),
                                source="ARUCO_PNP", angle_reliable=True,
                            ).get("ok")):
                        # PASS has priority over steering. Command zero now;
                        # the terminal decision still checks vehicle standstill.
                        requested = VelocityCommand(0.0, 0.0)
                    if mode6_probe:
                        from .reapproach_docking import reached
                        if reached(taught_target, marker_measurement, reapproach_plan["trigger_dz_mm"]):
                            mode6_trigger_latched = True
                        if mode6_trigger_latched:
                            requested = VelocityCommand(0., 0.)
                    marker_conflict_state = marker_conflict_guard.observe(
                        mono_now, taught_target, marker_measurement, proposal)
                    if marker_conflict_state == 'NEAR_CONFLICT_DIVERGING_STOP':
                        raise RuntimeError(
                            'marker near-target steering diverged: stop and check X/yaw trend '
                            'and physical steering direction')
                    if marker_measurement is not None and taught_target is not None:
                        marker_trend = marker_steer_trend.observe(
                            mono_now, float(marker_measurement['x_m'])-float(taught_target['x_m']),
                            float(marker_measurement['z_m'])-float(taught_target['z_m']),
                            proposal.w_rps, proposal.yaw_component_rps,
                            sent_w_rps=last_live_sent_cmd.omega,
                            measured_w_rps=last_w)
                        if marker_trend == 'ROTATION_FEEDBACK_OPPOSITE_STOP':
                            raise RuntimeError(
                                'marker docking stopped: commanded and measured rotation '
                                'have opposite signs for 0.8s; check actual steering polarity')
                        if marker_trend == 'X_DIVERGING_STOP_CHECK_STEERING_SIGN':
                            raise RuntimeError(
                                'marker docking stopped: persistent PnP X divergence '
                                'confirmed across two actual-motion windows; '
                                'check X steering direction and camera pose')
                    note = ("MARKER/FINAL_POSE_VERIFY" if precision_stop_started is not None
                            else f"MARKER/{proposal.reason}")
                    if (proposal.reason in {"TARGET_DEPTH_OVERSHOOT", "STEERING_UNCALIBRATED"}
                            or (proposal.reason == "NEAR_TARGET_NO_ROOM_FOR_CONFLICT"
                                and precision_stop_started is None)):
                        raise RuntimeError(f"marker docking refused motion: {proposal.reason}")
                    # A detected, fresh marker ROI owns this visual approach.
                    # Do not replace it with predictive FOV recovery. The
                    # downstream SEER/obstacle/e-stop/motor gates still apply.
                    if detection is not None:
                        marker_fov = fov_guard.filter_marker_roi_tracking(
                            requested, detection.corners_px,
                            (frame.shape[1], frame.shape[0]),
                            tracking_valid=bool(marker_tracking_measurement is not None
                                                and marker_control_measurement is not None),
                        )
                        requested = marker_fov.command
                        fov_predicted_margin_px = float(marker_fov.predicted_margin_px)
                        fov_guard_reason = str(marker_fov.reason)
                        if marker_fov.limited:
                            note += "; 마커 ROI 재검출 대기 · 정지"
                elif world_axis_lock_enabled and not world_axis_locked:
                    # Do not move until the physical tag normal has been
                    # converted to one stable map-frame axis.  This prevents
                    # camera/LiDAR frame-to-frame noise from moving the target
                    # while the AMR is already correcting toward it.
                    requested = VelocityCommand(0.0, 0.0)
                    lock_wait_s = max(0.0, time.monotonic() - stage_pose_wait_started_mono)
                    note = (
                        f"WORLD AXIS acquiring {len(world_axis_lock_candidates)}/"
                        f"{world_axis_lock_required_samples} LiDAR samples; robot held stationary"
                    )
                    if manual_stage and lock_wait_s > stage_initial_pose_timeout_s:
                        raise RuntimeError(
                            f"manual stage could not lock LiDAR world axis within "
                            f"{stage_initial_pose_timeout_s:.1f}s; stopped with automatic recovery disabled"
                        )
                elif manual_stage == "yaw":
                    # Stage 2: rotate in place only.  Do not call the normal
                    # controller because it may decide to re-centre or recover.
                    controller.phase = DockPhase.YAW_ALIGN
                    if visual.fused_yaw_rad is None:
                        requested = VelocityCommand(0.0, 0.0)
                        note = f"{note}; waiting for fused tag-axis yaw" if note else "waiting for fused tag-axis yaw"
                    else:
                        stage_yaw_history.append(float(visual.fused_yaw_rad))
                        yaw_sample = float(np.median(np.asarray(stage_yaw_history, dtype=float)))
                        requested, yaw_done = _manual_yaw_only_command(
                            yaw_sample,
                            speed_rps=stage_yaw_speed_rps,
                            tolerance_rad=stage_yaw_tolerance_rad,
                        )
                        if len(stage_yaw_history) >= 3 and yaw_done:
                            stage_complete = True
                            stage_complete_phase = "STAGE_YAW_DONE"
                            stage_complete_message = (
                                f"yaw-only complete: {math.degrees(yaw_sample):+.3f} deg; "
                                "translation was disabled and no recovery motion was used"
                            )
                        else:
                            note = (
                                f"manual yaw-only {math.degrees(yaw_sample):+.3f} deg -> "
                                f"{math.degrees(requested.omega):+.2f} deg/s"
                            )
                elif manual_stage == "straight":
                    # Stage 3: camera is range/visibility only.  Heading comes
                    # exclusively from the SEER map pose corrected by relative
                    # IMU yaw.  The starting heading is latched once and a very
                    # small w correction counters wheel/floor asymmetry.
                    controller.phase = DockPhase.STRAIGHT_APPROACH
                    if fusion_map_pose is None:
                        requested = VelocityCommand(0.0, 0.0)
                        note = f"{note}; waiting for SEER+IMU heading" if note else "waiting for SEER+IMU heading"
                    else:
                        current_x = float(fusion_map_pose[0])
                        current_y = float(fusion_map_pose[1])
                        current_heading = float(fusion_map_pose[2])
                        stage_straight_current_heading_rad = current_heading
                        if stage_straight_anchor is None:
                            stage_straight_anchor = (current_x, current_y, current_heading)
                        target_heading = float(stage_straight_anchor[2])
                        requested, stage_straight_heading_error_rad, stage_straight_cross_track_m = _manual_straight_heading_hold(
                            stage_straight_anchor,
                            (current_x, current_y, current_heading),
                            speed_mps=stage_straight_speed_mps,
                            kp=stage_straight_heading_kp,
                            deadband_rad=stage_straight_heading_deadband_rad,
                            limit_rps=stage_straight_heading_limit_rps,
                        )
                        stop_depth = stage_straight_stop_depth_m + stage_straight_stop_tolerance_m
                        if visual.tag_depth_m <= stop_depth:
                            requested = VelocityCommand(0.0, 0.0)
                            stage_complete = True
                            stage_complete_phase = "STAGE_STRAIGHT_DONE"
                            stage_complete_message = (
                                f"straight-only complete at tag_depth={visual.tag_depth_m:.3f} m; "
                                f"heading error={math.degrees(stage_straight_heading_error_rad):+.3f} deg, "
                                f"cross-track={stage_straight_cross_track_m*1000.0:+.1f} mm"
                            )
                        else:
                            note = (
                                f"manual straight IMU+SEER hold: heading error "
                                f"{math.degrees(stage_straight_heading_error_rad):+.3f} deg, "
                                f"cross-track {stage_straight_cross_track_m*1000.0:+.1f} mm; "
                                "camera steering OFF"
                            )
                else:
                    # v31: keep observing the marker axis during the forward leg,
                    # but never let a single live estimate move the control target.
                    # The one-time stationary near-field sync remains the trust
                    # hand-off.  After that, stable live candidates may only nudge
                    # the frozen map->dock anchor by a bounded 1 mm-class step.  A
                    # larger disagreement first stops and requires a second
                    # independent candidate window.  The final 0.80 m RC->wall
                    # zone is immutable: candidates are diagnostics only.
                    continuous_axis_hold_for_confirm = False
                    continuous_axis_applied_step_m = 0.0
                    continuous_axis_applied_yaw_step_rad = 0.0
                    continuous_phase = getattr(controller, "phase", None)
                    continuous_eligible = bool(
                        continuous_axis_enabled
                        and (near_axis_refresh_count >= 1 or world_axis_refresh_count >= 1)
                        and world_axis_lock_enabled
                        and world_axis_locked
                        and continuous_phase in (DockPhase.STRAIGHT_APPROACH, DockPhase.FINAL_HOLD)
                        and visual.tag_depth_m <= continuous_axis_start_depth_m
                        and localization_ok
                        and fusion_map_pose is not None
                        and measured is not None
                        and measurement_source == "LIDAR_WALL+RGB_CENTER"
                    )
                    if continuous_eligible:
                        live_wall_m = (
                            float(visual.wall_distance_m)
                            if visual.wall_distance_m is not None
                            and math.isfinite(float(visual.wall_distance_m))
                            else float(visual.base_distance_m)
                        )
                        if (
                            live_wall_m <= continuous_axis_freeze_wall_distance_m
                            or continuous_phase == DockPhase.FINAL_HOLD
                        ):
                            continuous_axis_final_freeze_latched = True
                        continuous_axis_frozen = bool(continuous_axis_final_freeze_latched)
                        if (
                            latest_laser_mono is not None
                            and latest_laser_mono != continuous_axis_last_laser_mono
                        ):
                            continuous_axis_candidates.append(
                                SeerTagRelativeFusion.anchor_pose_from_measurement(
                                    fusion_map_pose, measured
                                )
                            )
                            continuous_axis_last_laser_mono = latest_laser_mono

                        live_window = _world_axis_joint_consensus_window(
                            continuous_axis_candidates,
                            required_samples=continuous_axis_required_samples,
                            position_inlier_m=continuous_axis_position_inlier_m,
                            yaw_inlier_rad=continuous_axis_yaw_inlier_rad,
                        )
                        if live_window is None:
                            continuous_axis_status = (
                                "FINAL_FROZEN_COLLECTING"
                                if continuous_axis_frozen
                                else f"COLLECTING_{len(continuous_axis_candidates)}/{continuous_axis_required_samples}"
                            )
                        else:
                            (
                                live_anchor,
                                continuous_axis_position_spread_m,
                                continuous_axis_yaw_spread_rad,
                                _continuous_pos_inliers,
                                _continuous_yaw_inliers,
                                continuous_axis_joint_inliers,
                                _continuous_raw_pos_spread,
                                _continuous_raw_yaw_spread,
                            ) = live_window
                            current_anchor = tag_localization_fusion.export_anchor_pose()
                            if current_anchor is not None:
                                continuous_axis_candidate_delta_m = math.hypot(
                                    float(live_anchor[0]) - float(current_anchor[0]),
                                    float(live_anchor[1]) - float(current_anchor[1]),
                                )
                                continuous_axis_candidate_yaw_delta_rad = abs(
                                    wrap_angle(float(live_anchor[2]) - float(current_anchor[2]))
                                )
                            else:
                                continuous_axis_candidate_delta_m = None
                                continuous_axis_candidate_yaw_delta_rad = None

                            consensus_ok = bool(
                                continuous_axis_joint_inliers >= continuous_axis_min_inliers
                                and current_anchor is not None
                                and continuous_axis_candidate_delta_m is not None
                                and continuous_axis_candidate_yaw_delta_rad is not None
                            )
                            if not consensus_ok:
                                continuous_axis_status = (
                                    f"CONSENSUS_REJECT_{continuous_axis_joint_inliers}/"
                                    f"{continuous_axis_required_samples}"
                                )
                            elif continuous_axis_frozen:
                                # Keep observing the live axis, but the terminal
                                # controller chases one fixed target from here on.
                                continuous_axis_pending_anchor = None
                                continuous_axis_confirmed_tracking = False
                                continuous_axis_status = "FINAL_FROZEN"
                            else:
                                assert continuous_axis_candidate_delta_m is not None
                                assert continuous_axis_candidate_yaw_delta_rad is not None
                                delta_m = float(continuous_axis_candidate_delta_m)
                                delta_yaw = float(continuous_axis_candidate_yaw_delta_rad)
                                small_live_bias = bool(
                                    delta_m <= continuous_axis_small_delta_m
                                    and delta_yaw <= continuous_axis_small_yaw_delta_rad
                                )
                                confirmable_bias = bool(
                                    delta_m <= continuous_axis_confirm_max_delta_m
                                    and delta_yaw <= continuous_axis_confirm_max_yaw_delta_rad
                                )

                                if small_live_bias:
                                    continuous_axis_pending_anchor = None
                                    continuous_axis_confirmed_tracking = False
                                    needs_nudge = bool(
                                        delta_m >= continuous_axis_min_adjust_delta_m
                                        or delta_yaw >= continuous_axis_min_adjust_yaw_rad
                                    )
                                    if needs_nudge:
                                        (
                                            continuous_axis_applied_step_m,
                                            continuous_axis_applied_yaw_step_rad,
                                        ) = tag_localization_fusion.nudge_anchor_towards(
                                            live_anchor,
                                            max_position_step_m=continuous_axis_position_step_m,
                                            max_yaw_step_rad=continuous_axis_yaw_step_rad,
                                        )
                                        continuous_axis_adjustment_count += 1
                                        continuous_axis_status = "TRACK_NUDGE"
                                    else:
                                        continuous_axis_status = "TRACK_STABLE"
                                elif confirmable_bias:
                                    if continuous_axis_confirmed_tracking and continuous_axis_pending_anchor is not None:
                                        match_m = math.hypot(
                                            float(live_anchor[0]) - float(continuous_axis_pending_anchor[0]),
                                            float(live_anchor[1]) - float(continuous_axis_pending_anchor[1]),
                                        )
                                        match_yaw = abs(wrap_angle(
                                            float(live_anchor[2]) - float(continuous_axis_pending_anchor[2])
                                        ))
                                        if (
                                            match_m <= continuous_axis_confirm_match_m
                                            and match_yaw <= continuous_axis_confirm_match_yaw_rad
                                        ):
                                            (
                                                continuous_axis_applied_step_m,
                                                continuous_axis_applied_yaw_step_rad,
                                            ) = tag_localization_fusion.nudge_anchor_towards(
                                                live_anchor,
                                                max_position_step_m=continuous_axis_position_step_m,
                                                max_yaw_step_rad=continuous_axis_yaw_step_rad,
                                            )
                                            continuous_axis_adjustment_count += 1
                                            continuous_axis_pending_anchor = tuple(float(v) for v in live_anchor)
                                            continuous_axis_status = "CONFIRMED_NUDGE"
                                        else:
                                            continuous_axis_confirmed_tracking = False
                                            continuous_axis_pending_anchor = tuple(float(v) for v in live_anchor)
                                            continuous_axis_candidates.clear()
                                            continuous_axis_last_laser_mono = latest_laser_mono
                                            continuous_axis_hold_for_confirm = True
                                            continuous_axis_status = "CONFIRM_RESET"
                                    elif continuous_axis_pending_anchor is None:
                                        continuous_axis_pending_anchor = tuple(float(v) for v in live_anchor)
                                        continuous_axis_candidates.clear()
                                        continuous_axis_last_laser_mono = latest_laser_mono
                                        continuous_axis_hold_for_confirm = True
                                        continuous_axis_status = "CONFIRM_PENDING"
                                    else:
                                        match_m = math.hypot(
                                            float(live_anchor[0]) - float(continuous_axis_pending_anchor[0]),
                                            float(live_anchor[1]) - float(continuous_axis_pending_anchor[1]),
                                        )
                                        match_yaw = abs(wrap_angle(
                                            float(live_anchor[2]) - float(continuous_axis_pending_anchor[2])
                                        ))
                                        if (
                                            match_m <= continuous_axis_confirm_match_m
                                            and match_yaw <= continuous_axis_confirm_match_yaw_rad
                                        ):
                                            continuous_axis_confirmed_tracking = True
                                            continuous_axis_pending_anchor = tuple(float(v) for v in live_anchor)
                                            (
                                                continuous_axis_applied_step_m,
                                                continuous_axis_applied_yaw_step_rad,
                                            ) = tag_localization_fusion.nudge_anchor_towards(
                                                live_anchor,
                                                max_position_step_m=continuous_axis_position_step_m,
                                                max_yaw_step_rad=continuous_axis_yaw_step_rad,
                                            )
                                            continuous_axis_adjustment_count += 1
                                            continuous_axis_status = "CONFIRMED_NUDGE"
                                        else:
                                            continuous_axis_pending_anchor = tuple(float(v) for v in live_anchor)
                                            continuous_axis_candidates.clear()
                                            continuous_axis_last_laser_mono = latest_laser_mono
                                            continuous_axis_hold_for_confirm = True
                                            continuous_axis_status = "CONFIRM_RETRY"
                                else:
                                    # A >60 mm / >2 deg jump after the stationary
                                    # near sync is not something to chase while
                                    # moving.  Stop, keep measuring, and leave the
                                    # trusted axis unchanged.  This explicitly
                                    # prevents the old 72 mm late-axis jump.
                                    continuous_axis_confirmed_tracking = False
                                    continuous_axis_pending_anchor = tuple(float(v) for v in live_anchor)
                                    continuous_axis_candidates.clear()
                                    continuous_axis_last_laser_mono = latest_laser_mono
                                    continuous_axis_hold_for_confirm = True
                                    continuous_axis_status = "DIVERGENCE_HOLD"

                                if continuous_axis_applied_step_m > 0.0 or continuous_axis_applied_yaw_step_rad > 0.0:
                                    adjusted_anchor = tag_localization_fusion.export_anchor_pose()
                                    if adjusted_anchor is not None:
                                        world_axis_lock_source = (
                                            "CONTINUOUS BOUNDED AXIS "
                                            f"step={continuous_axis_applied_step_m*1000.0:.2f}mm/"
                                            f"{math.degrees(continuous_axis_applied_yaw_step_rad):.3f}deg"
                                        )
                                        world_axis_lock_saved_at = time.time()
                                        _save_world_axis_lock(
                                            world_axis_lock_file,
                                            anchor_pose=adjusted_anchor,
                                            robot_ip=str(getattr(vehicle, "robot_ip", "") or ""),
                                            source=world_axis_lock_source,
                                            sample_count=continuous_axis_required_samples,
                                        )
                    else:
                        continuous_axis_frozen = bool(continuous_axis_final_freeze_latched)
                        if near_axis_refresh_count < 1 and world_axis_refresh_count < 1:
                            continuous_axis_status = "WAIT_POST_YAW"
                        elif visual.tag_depth_m > continuous_axis_start_depth_m:
                            continuous_axis_status = "WAIT_DEPTH"

                    phase_before_command = getattr(controller, "phase", None)
                    if live:
                        if continuous_axis_hold_for_confirm:
                            requested = VelocityCommand(0.0, 0.0)
                            note = (
                                f"{note}; CONT AXIS {continuous_axis_status}: "
                                f"live Δ={0.0 if continuous_axis_candidate_delta_m is None else continuous_axis_candidate_delta_m*1000.0:.1f}mm/"
                                f"{0.0 if continuous_axis_candidate_yaw_delta_rad is None else math.degrees(continuous_axis_candidate_yaw_delta_rad):.2f}deg; robot held for independent confirmation"
                                if note else
                                f"CONT AXIS {continuous_axis_status}: robot held for independent confirmation"
                            )
                        else:
                            requested = controller.command(visual)
                    else:
                        # PREVIEW is observation-only.  Do not advance the docking
                        # controller state machine here: a geometry/visibility
                        # condition that would legitimately ABORT a real docking
                        # run must not tear down the camera stream used by the
                        # calibration wizard.  Motion is already disabled in
                        # PREVIEW; keep the controller phase unchanged and publish
                        # a zero request while RGB-D/LiDAR/pose telemetry continues.
                        requested = VelocityCommand(0.0, 0.0)
                        note = (
                            f"{note}; PREVIEW observation-only"
                            if note else "PREVIEW observation-only"
                        )

                    # The post-yaw refresh must contain samples acquired only
                    # *after* yaw alignment/hold has completed.  Older FIX6
                    # builds could pre-fill this deque during YAW_ALIGN/HOLD,
                    # so the apparent "refresh" could reuse measurements from
                    # before the requested phase boundary.  Reset the window on
                    # the exact transition and start collecting on subsequent
                    # fresh LiDAR ticks while POST_YAW_AXIS_REFRESH is active.
                    if (
                        phase_before_command != DockPhase.POST_YAW_AXIS_REFRESH
                        and getattr(controller, "phase", None) == DockPhase.POST_YAW_AXIS_REFRESH
                    ):
                        world_axis_refresh_candidates.clear()
                        world_axis_refresh_last_laser_mono = None
                        world_axis_refresh_hold_since = None
                        world_axis_refresh_reject_reason = ""
                        world_axis_refresh_pending_anchor = None
                        world_axis_refresh_pending_reason = ""

                    # Mandatory post-yaw axis refresh.  This intentionally uses
                    # the same stable-median acceptance function as the initial
                    # marker-axis lock.  Yaw must already be verified before this
                    # phase can run; after the refreshed anchor is frozen, final
                    # rotation-centre-first final motion is released immediately.
                    if (
                        not manual_stage
                        and world_axis_lock_enabled
                        and world_axis_locked
                        and world_axis_refresh_enabled
                        and world_axis_refresh_count < world_axis_refresh_max_count
                        and getattr(controller, "phase", None) == DockPhase.POST_YAW_AXIS_REFRESH
                    ):
                        refresh_anchor = _stable_world_axis_anchor(
                            world_axis_refresh_candidates,
                            required_samples=world_axis_refresh_required_samples,
                            max_position_spread_m=world_axis_refresh_max_position_spread_m,
                            max_yaw_spread_rad=world_axis_refresh_max_yaw_spread_rad,
                        )
                        old_anchor = tag_localization_fusion.export_anchor_pose()
                        if refresh_anchor is not None:
                            if old_anchor is not None:
                                world_axis_refresh_shift_m = math.hypot(
                                    float(refresh_anchor[0]) - float(old_anchor[0]),
                                    float(refresh_anchor[1]) - float(old_anchor[1]),
                                )
                                world_axis_refresh_yaw_shift_rad = abs(
                                    wrap_angle(float(refresh_anchor[2]) - float(old_anchor[2]))
                                )
                            else:
                                world_axis_refresh_shift_m = None
                                world_axis_refresh_yaw_shift_rad = None

                            samples = np.asarray(list(world_axis_refresh_candidates), dtype=float)
                            if len(samples):
                                world_axis_refresh_position_spread_m = float(max(
                                    np.ptp(samples[:, 0]), np.ptp(samples[:, 1])
                                ))
                                yaw_ref = float(samples[-1, 2])
                                yaw_unwrapped = np.asarray([
                                    yaw_ref + wrap_angle(float(v) - yaw_ref) for v in samples[:, 2]
                                ], dtype=float)
                                world_axis_refresh_yaw_spread_rad = float(np.ptp(yaw_unwrapped))
                                world_axis_refresh_position_inliers = len(samples)
                                world_axis_refresh_yaw_inliers = len(samples)

                            hard_reject: list[str] = []
                            if (
                                world_axis_refresh_shift_m is not None
                                and world_axis_refresh_shift_m > world_axis_refresh_max_shift_m
                            ):
                                hard_reject.append(
                                    f"shift {world_axis_refresh_shift_m*1000.0:.1f}mm > hard "
                                    f"{world_axis_refresh_max_shift_m*1000.0:.1f}mm"
                                )
                            if (
                                world_axis_refresh_yaw_shift_rad is not None
                                and world_axis_refresh_yaw_shift_rad > world_axis_refresh_max_yaw_shift_rad
                            ):
                                hard_reject.append(
                                    f"yaw shift {math.degrees(world_axis_refresh_yaw_shift_rad):.2f}deg > hard "
                                    f"{math.degrees(world_axis_refresh_max_yaw_shift_rad):.2f}deg"
                                )

                            direct_accept = bool(
                                old_anchor is None
                                or (
                                    world_axis_refresh_shift_m is not None
                                    and world_axis_refresh_yaw_shift_rad is not None
                                    and world_axis_refresh_shift_m <= world_axis_refresh_direct_accept_shift_m
                                    and world_axis_refresh_yaw_shift_rad <= world_axis_refresh_direct_accept_yaw_shift_rad
                                )
                            )
                            accepted_anchor: tuple[float, float, float] | None = None
                            confirmation_note = ""

                            if hard_reject:
                                world_axis_refresh_reject_reason = "; ".join(hard_reject)
                                world_axis_refresh_pending_anchor = None
                                world_axis_refresh_pending_reason = ""
                                # Drop this complete window and require fresh
                                # measurements. Motion remains zero while the
                                # bounded refresh timeout continues counting.
                                world_axis_refresh_candidates.clear()
                                world_axis_refresh_last_laser_mono = None
                                reject_note = (
                                    f"POST-YAW AXIS REFRESH hard reject: "
                                    f"{world_axis_refresh_reject_reason}"
                                )
                                note = f"{note}; {reject_note}" if note else reject_note
                            elif direct_accept:
                                accepted_anchor = refresh_anchor
                                world_axis_refresh_pending_anchor = None
                                world_axis_refresh_pending_reason = ""
                                world_axis_refresh_reject_reason = ""
                            elif world_axis_refresh_pending_anchor is None:
                                # The correction is larger than the direct band
                                # but still inside the physical sanity bound.
                                # Do not discard it as "unstable": require one
                                # more fresh stable window to reproduce it.
                                world_axis_refresh_pending_anchor = tuple(
                                    float(v) for v in refresh_anchor
                                )
                                world_axis_refresh_pending_reason = (
                                    f"large stable correction "
                                    f"{(world_axis_refresh_shift_m or 0.0)*1000.0:.1f}mm/"
                                    f"{math.degrees(world_axis_refresh_yaw_shift_rad or 0.0):.2f}deg "
                                    "awaiting second-window confirmation"
                                )
                                world_axis_refresh_reject_reason = world_axis_refresh_pending_reason
                                world_axis_refresh_candidates.clear()
                                world_axis_refresh_last_laser_mono = None
                                pending_note = (
                                    f"POST-YAW AXIS REFRESH {world_axis_refresh_pending_reason}"
                                )
                                note = f"{note}; {pending_note}" if note else pending_note
                            else:
                                pending_anchor = world_axis_refresh_pending_anchor
                                confirm_position_m = math.hypot(
                                    float(refresh_anchor[0]) - float(pending_anchor[0]),
                                    float(refresh_anchor[1]) - float(pending_anchor[1]),
                                )
                                confirm_yaw_rad = abs(
                                    wrap_angle(float(refresh_anchor[2]) - float(pending_anchor[2]))
                                )
                                if (
                                    confirm_position_m <= world_axis_refresh_confirm_position_m
                                    and confirm_yaw_rad <= world_axis_refresh_confirm_yaw_rad
                                ):
                                    # Blend the two independent stable-window
                                    # medians. This reduces one-window bias while
                                    # preserving the fresh post-yaw geometry.
                                    accepted_anchor = (
                                        0.5 * (float(pending_anchor[0]) + float(refresh_anchor[0])),
                                        0.5 * (float(pending_anchor[1]) + float(refresh_anchor[1])),
                                        wrap_angle(
                                            float(pending_anchor[2])
                                            + 0.5
                                            * wrap_angle(
                                                float(refresh_anchor[2]) - float(pending_anchor[2])
                                            )
                                        ),
                                    )
                                    if old_anchor is not None:
                                        world_axis_refresh_shift_m = math.hypot(
                                            float(accepted_anchor[0]) - float(old_anchor[0]),
                                            float(accepted_anchor[1]) - float(old_anchor[1]),
                                        )
                                        world_axis_refresh_yaw_shift_rad = abs(
                                            wrap_angle(
                                                float(accepted_anchor[2]) - float(old_anchor[2])
                                            )
                                        )
                                    confirmation_note = (
                                        f"confirmed by second stable window "
                                        f"delta={confirm_position_m*1000.0:.1f}mm/"
                                        f"{math.degrees(confirm_yaw_rad):.2f}deg"
                                    )
                                    world_axis_refresh_pending_anchor = None
                                    world_axis_refresh_pending_reason = ""
                                    world_axis_refresh_reject_reason = ""
                                else:
                                    # The large correction did not reproduce.
                                    # Keep the newest stable window as the next
                                    # confirmation reference and remain stopped.
                                    world_axis_refresh_pending_anchor = tuple(
                                        float(v) for v in refresh_anchor
                                    )
                                    world_axis_refresh_pending_reason = (
                                        f"large correction confirmation moved "
                                        f"{confirm_position_m*1000.0:.1f}mm/"
                                        f"{math.degrees(confirm_yaw_rad):.2f}deg; "
                                        "collecting another fresh window"
                                    )
                                    world_axis_refresh_reject_reason = world_axis_refresh_pending_reason
                                    world_axis_refresh_candidates.clear()
                                    world_axis_refresh_last_laser_mono = None
                                    retry_note = (
                                        f"POST-YAW AXIS REFRESH {world_axis_refresh_pending_reason}"
                                    )
                                    note = f"{note}; {retry_note}" if note else retry_note

                            if accepted_anchor is not None:
                                tag_localization_fusion.restore_anchor_pose(accepted_anchor, frozen=True)
                                world_axis_refresh_count += 1
                                world_axis_lock_sample_count = world_axis_refresh_required_samples
                                world_axis_lock_source = (
                                    f"POST_YAW LIDAR_WALL+RGB_CENTER median({world_axis_refresh_required_samples}) "
                                    f"same-as-initial refresh#{world_axis_refresh_count}"
                                )
                                world_axis_lock_saved_at = time.time()
                                _save_world_axis_lock(
                                    world_axis_lock_file,
                                    anchor_pose=accepted_anchor,
                                    robot_ip=str(getattr(vehicle, "robot_ip", "") or ""),
                                    source=world_axis_lock_source,
                                    sample_count=world_axis_refresh_required_samples,
                                )
                                controller.notify_world_axis_refresh_for_straight()
                                requested = controller.command(visual)
                                world_axis_refresh_candidates.clear()
                                world_axis_refresh_hold_since = None
                                world_axis_refresh_reject_reason = ""
                                world_axis_refresh_pending_anchor = None
                                world_axis_refresh_pending_reason = ""
                                shift_text = (
                                    f" shift={world_axis_refresh_shift_m*1000.0:.1f}mm"
                                    if world_axis_refresh_shift_m is not None else ""
                                )
                                confirm_text = (
                                    f" ({confirmation_note})" if confirmation_note else ""
                                )
                                note = (
                                    f"{note}; POST-YAW WORLD AXIS REFRESH{shift_text}{confirm_text} "
                                    "-> early near-field sync then rotation-centre-first precision approach"
                                    if note else
                                    f"POST-YAW WORLD AXIS REFRESH{shift_text}{confirm_text} "
                                    "-> early near-field sync then rotation-centre-first precision approach"
                                )

                        if world_axis_refresh_count < world_axis_refresh_max_count:
                            world_axis_refresh_hold_since = world_axis_refresh_hold_since or time.monotonic()
                            requested = VelocityCommand(0.0, 0.0)
                            refresh_hold_elapsed = time.monotonic() - world_axis_refresh_hold_since
                            note = (
                                f"{note}; POST-YAW AXIS REFRESH "
                                f"{len(world_axis_refresh_candidates)}/{world_axis_refresh_required_samples} initial-style samples "
                                f"({refresh_hold_elapsed:.1f}/{world_axis_refresh_timeout_s:.1f}s)"
                                if note else
                                f"POST-YAW AXIS REFRESH {len(world_axis_refresh_candidates)}/"
                                f"{world_axis_refresh_required_samples} initial-style samples "
                                f"({refresh_hold_elapsed:.1f}/{world_axis_refresh_timeout_s:.1f}s)"
                            )
                            if refresh_hold_elapsed > world_axis_refresh_timeout_s:
                                refresh_failure_detail = (
                                    world_axis_refresh_pending_reason
                                    or world_axis_refresh_reject_reason
                                    or "no stable LIDAR+RGB candidate window"
                                )
                                raise RuntimeError(
                                    "post-yaw marker-axis refresh fail-closed before final approach: "
                                    f"{refresh_failure_detail}; final approach is fail-closed"
                                )

                    # Near-field marker-axis refresh.  Only one candidate is
                    # accepted per fresh LiDAR poll so the median cannot be
                    # falsely filled by repeating the same scan in the faster
                    # camera/control loop.  Samples may be observed from 0.78 m,
                    # but once the 0.68 m force-stop boundary is crossed we
                    # discard moving samples and rebuild the mandatory five-scan
                    # median while the AMR is stationary.  This avoids mixing
                    # SEER pose / LiDAR timing skew from the final creep into the
                    # precision axis update.
                    near_phase = getattr(controller, "phase", None)
                    # Forward-first EARLY sync.  The 2026-09-10 11:03 run
                    # proved that waiting for RC capture + exact yaw delayed the
                    # near-field axis rebuild until tag depth ~=0.706 m.  That
                    # refresh then moved the axis by ~72 mm and forced a reverse.
                    # Rebuild immediately after the validated post-yaw lock once
                    # the tag is inside the near-field activation range.  The AMR
                    # is held stationary for fresh LiDAR scans, so RC capture
                    # starts on the best axis while ample forward room remains.
                    # Do not rebuild the precision axis while the chassis still
                    # carries the coarse-yaw residual.  The failed 11:54 run
                    # started this hold at yaw ~= -2.8 deg; the RGB ray/wall
                    # intersection then produced two recurring outliers and the
                    # 6/7 gate timed out.  First capture RC to the pre-sync 2 mm
                    # band and square yaw, then sample the fresh axis.
                    near_sync_hold_active = bool(
                        getattr(controller, "near_axis_sync_hold_active", False)
                    )
                    near_sync_yaw = getattr(controller, "verification_yaw_rad", None)
                    if near_sync_yaw is None and visual.fused_yaw_rad is not None:
                        near_sync_yaw = float(visual.fused_yaw_rad)
                    near_sync_yaw_ok = bool(
                        near_sync_yaw is not None
                        and math.isfinite(float(near_sync_yaw))
                        and abs(float(near_sync_yaw)) <= near_axis_sync_yaw_gate_rad
                    )
                    near_sync_ready = bool(
                        near_sync_hold_active
                        or (
                            world_axis_refresh_count >= 1
                            and bool(getattr(controller, "final_rc_locked", False))
                            and bool(getattr(controller, "final_yaw_zero_locked", False))
                            and near_sync_yaw_ok
                        )
                    )
                    if (
                        not manual_stage
                        and near_axis_refresh_enabled
                        and near_axis_refresh_count < near_axis_refresh_max_count
                        and near_sync_ready
                        and near_phase in (DockPhase.STRAIGHT_APPROACH, DockPhase.FINAL_HOLD)
                        and visual.tag_depth_m <= near_axis_refresh_activation_depth_m
                        and world_axis_lock_enabled
                        and world_axis_locked
                        and localization_ok
                        and fusion_map_pose is not None
                        and measured is not None
                        and measurement_source == "LIDAR_WALL+RGB_CENTER"
                    ):
                        # This refresh is always stationary.  Performing it
                        # before final RC capture prevents motion/SEER-LiDAR
                        # timing skew and avoids discovering a large axis shift
                        # only after most forward room has already been spent.
                        force_hold = True
                        # At/below the force-stop boundary the precision window
                        # must be built from measurements taken after the AMR is
                        # actually stationary, not merely after a zero command
                        # was requested.  SEER velocity plus IMU yaw-rate are
                        # used so residual coast/reconnect dead-man motion cannot
                        # contaminate the 5-scan median.
                        near_wall_m = (
                            float(visual.wall_distance_m)
                            if visual.wall_distance_m is not None and math.isfinite(float(visual.wall_distance_m))
                            else float(visual.base_distance_m)
                        )
                        if seer_map_pose is not None and math.isfinite(near_wall_m):
                            near_now = time.monotonic()
                            near_axis_stationary_history.append((
                                near_now,
                                float(seer_map_pose[0]),
                                float(seer_map_pose[1]),
                                float(seer_map_pose[2]),
                                near_wall_m,
                            ))
                            near_axis_imu_rate_history.append((near_now, abs(float(imu_yaw_rate_rps))))
                        near_cutoff = time.monotonic() - 0.65
                        while near_axis_stationary_history and near_axis_stationary_history[0][0] < near_cutoff:
                            near_axis_stationary_history.popleft()
                        while near_axis_imu_rate_history and near_axis_imu_rate_history[0][0] < near_cutoff:
                            near_axis_imu_rate_history.popleft()
                        near_pose_stationary, _near_pos_span, _near_yaw_span, _near_wall_span = (
                            _final_stationary_window_metrics(
                                near_axis_stationary_history,
                                min_span_s=0.30,
                                pose_span_m=0.005,
                                yaw_span_rad=math.radians(0.20),
                                wall_span_m=0.006,
                            )
                        )
                        near_imu_rate_median = (
                            float(np.median([v[1] for v in near_axis_imu_rate_history]))
                            if near_axis_imu_rate_history
                            else float("inf")
                        )
                        near_stationary = bool(
                            near_pose_stationary
                            and near_imu_rate_median <= 0.015
                        )
                        if force_hold and near_axis_sync_started_at is None:
                            near_axis_sync_started_at = time.monotonic()
                            near_axis_refresh_hold_since = None
                            near_axis_refresh_candidates.clear()
                            near_axis_stationary_history.clear()
                            near_axis_imu_rate_history.clear()
                            # Any stationarity result computed earlier in this
                            # camera tick predates the transactional hold.  Force
                            # a fresh >=0.30 s stationary window after the stop.
                            near_stationary = False
                            if hasattr(controller, "begin_near_axis_sync_hold"):
                                controller.begin_near_axis_sync_hold()
                            # The scan visible on the boundary frame may have
                            # been captured while still moving.  Mark it consumed
                            # and wait for the next distinct scan after stop.
                            near_axis_refresh_last_laser_mono = latest_laser_mono
                            near_axis_position_spread_m = None
                            near_axis_yaw_spread_rad = None
                            near_axis_position_inliers = 0
                            near_axis_yaw_inliers = 0
                            near_axis_joint_inliers = 0
                            near_axis_raw_position_spread_m = None
                            near_axis_raw_yaw_spread_rad = None
                            near_axis_shift_m = None
                            near_axis_yaw_shift_rad = None
                            near_axis_reject_reason = "waiting for measured zero motion"

                        # The fresh-scan timeout starts only after physical
                        # stationarity is proven.  If motion reappears, discard
                        # the partial window and restart the sampling clock, but
                        # keep the stationary hold latched.
                        if force_hold and not near_stationary:
                            if near_axis_refresh_hold_since is not None or near_axis_refresh_candidates:
                                near_axis_refresh_candidates.clear()
                                near_axis_refresh_hold_since = None
                                near_axis_refresh_last_laser_mono = latest_laser_mono
                            near_axis_reject_reason = "waiting for measured zero motion"
                        elif force_hold and near_stationary and near_axis_refresh_hold_since is None:
                            near_axis_refresh_hold_since = time.monotonic()
                            near_axis_refresh_candidates.clear()
                            near_axis_refresh_last_laser_mono = latest_laser_mono
                            near_axis_reject_reason = "collecting stationary fresh samples"

                        if (
                            latest_laser_mono is not None
                            and latest_laser_mono != near_axis_refresh_last_laser_mono
                            and near_stationary
                        ):
                            near_axis_refresh_candidates.append(
                                SeerTagRelativeFusion.anchor_pose_from_measurement(
                                    fusion_map_pose, measured
                                )
                            )
                            near_axis_refresh_last_laser_mono = latest_laser_mono

                        near_window = _world_axis_joint_consensus_window(
                            near_axis_refresh_candidates,
                            required_samples=near_axis_refresh_required_samples,
                            position_inlier_m=near_axis_refresh_max_position_spread_m,
                            yaw_inlier_rad=near_axis_refresh_max_yaw_spread_rad,
                        )
                        old_anchor = tag_localization_fusion.export_anchor_pose()
                        near_anchor = None
                        if near_window is not None:
                            (
                                candidate_anchor,
                                near_axis_position_spread_m,
                                near_axis_yaw_spread_rad,
                                near_axis_position_inliers,
                                near_axis_yaw_inliers,
                                near_axis_joint_inliers,
                                near_axis_raw_position_spread_m,
                                near_axis_raw_yaw_spread_rad,
                            ) = near_window
                            near_anchor = candidate_anchor

                        if near_anchor is not None and old_anchor is not None:
                            near_axis_shift_m = math.hypot(
                                float(near_anchor[0]) - float(old_anchor[0]),
                                float(near_anchor[1]) - float(old_anchor[1]),
                            )
                            near_axis_yaw_shift_rad = abs(
                                wrap_angle(float(near_anchor[2]) - float(old_anchor[2]))
                            )
                            strong_consensus = bool(
                                near_axis_joint_inliers >= near_axis_refresh_min_inliers
                            )
                            # A small correction is safe to accept from a 5/7
                            # joint majority: even the worst case only nudges the
                            # already-validated post-yaw axis by <=10 mm / 0.25 deg,
                            # and the final 0.1 mm RC/camera gates are still ahead.
                            # Larger corrections retain the stronger 6/7 rule.
                            small_shift_consensus = bool(
                                near_axis_joint_inliers >= near_axis_refresh_relaxed_min_inliers
                                and near_axis_shift_m <= near_axis_refresh_relaxed_max_shift_m
                                and near_axis_yaw_shift_rad <= near_axis_refresh_relaxed_max_yaw_shift_rad
                            )
                            robust_window_ok = bool(strong_consensus or small_shift_consensus)
                            shift_ok = bool(
                                near_axis_shift_m <= near_axis_refresh_max_shift_m
                                and near_axis_yaw_shift_rad <= near_axis_refresh_max_yaw_shift_rad
                            )
                            if robust_window_ok and shift_ok:
                                tag_localization_fusion.restore_anchor_pose(near_anchor, frozen=True)
                                near_axis_refresh_count += 1
                                near_axis_refresh_applied_depth_m = float(visual.tag_depth_m)
                                near_axis_reject_reason = ""
                                world_axis_lock_sample_count = near_axis_refresh_required_samples
                                world_axis_lock_source = (
                                    f"NEAR_FIELD LIDAR_WALL+RGB_CENTER median({near_axis_refresh_required_samples}) "
                                    f"depth={visual.tag_depth_m:.3f}m shift={near_axis_shift_m*1000.0:.1f}mm"
                                )
                                world_axis_lock_saved_at = time.time()
                                _save_world_axis_lock(
                                    world_axis_lock_file,
                                    anchor_pose=near_anchor,
                                    robot_ip=str(getattr(vehicle, "robot_ip", "") or ""),
                                    source=world_axis_lock_source,
                                    sample_count=near_axis_refresh_required_samples,
                                )
                                controller.notify_near_axis_refresh_for_straight()
                                # If the strict controller happened to touch the
                                # depth gate before the refresh completed, reopen
                                # STRAIGHT_APPROACH so the new axis can actually
                                # be converged instead of remaining frozen.
                                controller.phase = DockPhase.STRAIGHT_APPROACH
                                # If the median completed while still above the
                                # 0.68 m force-stop boundary, preserve the current
                                # forward command.  The next fresh fused frame
                                # applies the new-axis precision correction with
                                # no artificial stop pulse.  When force_hold was
                                # already active the robot is intentionally
                                # stationary, so zero remains correct for this
                                # hand-off frame.
                                if force_hold:
                                    requested = VelocityCommand(0.0, 0.0)
                                near_axis_refresh_candidates.clear()
                                near_axis_stationary_history.clear()
                                near_axis_imu_rate_history.clear()
                                near_axis_refresh_hold_since = None
                                near_axis_sync_started_at = None
                                note = (
                                    f"{note}; NEAR AXIS REFRESH depth={visual.tag_depth_m:.3f}m "
                                    f"shift={near_axis_shift_m*1000.0:.1f}mm -> continuous precision recenter"
                                    if note else
                                    f"NEAR AXIS REFRESH depth={visual.tag_depth_m:.3f}m "
                                    f"shift={near_axis_shift_m*1000.0:.1f}mm -> continuous precision recenter"
                                )
                            else:
                                reasons: list[str] = []
                                if not robust_window_ok:
                                    reasons.append(
                                        f"inliers joint={near_axis_joint_inliers}/{near_axis_refresh_required_samples} "
                                        f"pos={near_axis_position_inliers}/{near_axis_refresh_required_samples} "
                                        f"yaw={near_axis_yaw_inliers}/{near_axis_refresh_required_samples}"
                                    )
                                if near_axis_shift_m > near_axis_refresh_max_shift_m:
                                    reasons.append(
                                        f"shift={near_axis_shift_m*1000.0:.1f}mm>"
                                        f"{near_axis_refresh_max_shift_m*1000.0:.1f}mm"
                                    )
                                if near_axis_yaw_shift_rad > near_axis_refresh_max_yaw_shift_rad:
                                    reasons.append(
                                        f"yawShift={math.degrees(near_axis_yaw_shift_rad):.2f}deg>"
                                        f"{math.degrees(near_axis_refresh_max_yaw_shift_rad):.2f}deg"
                                    )
                                near_axis_reject_reason = "; ".join(reasons) or "median rejected"
                            if force_hold and near_axis_refresh_count < near_axis_refresh_max_count:
                                requested = VelocityCommand(0.0, 0.0)
                        elif force_hold:
                            requested = VelocityCommand(0.0, 0.0)

                        if (
                            near_axis_refresh_count < near_axis_refresh_max_count
                            and force_hold
                        ):
                            hold_now = time.monotonic()
                            requested = VelocityCommand(0.0, 0.0)
                            settle_elapsed = (
                                0.0 if near_axis_sync_started_at is None
                                else hold_now - near_axis_sync_started_at
                            )
                            sample_elapsed = (
                                0.0 if near_axis_refresh_hold_since is None
                                else hold_now - near_axis_refresh_hold_since
                            )
                            if near_axis_refresh_hold_since is None:
                                note = (
                                    f"{note}; NEAR AXIS settling for stationary fresh samples "
                                    f"({settle_elapsed:.1f}/{near_axis_refresh_settle_timeout_s:.1f}s)"
                                    if note else
                                    f"NEAR AXIS settling for stationary fresh samples "
                                    f"({settle_elapsed:.1f}/{near_axis_refresh_settle_timeout_s:.1f}s)"
                                )
                            else:
                                note = (
                                    f"{note}; NEAR AXIS hold {len(near_axis_refresh_candidates)}/"
                                    f"{near_axis_refresh_required_samples} fresh LiDAR samples "
                                    f"({sample_elapsed:.1f}/{near_axis_refresh_max_hold_s:.1f}s)"
                                    if note else
                                    f"NEAR AXIS hold {len(near_axis_refresh_candidates)}/"
                                    f"{near_axis_refresh_required_samples} fresh LiDAR samples "
                                    f"({sample_elapsed:.1f}/{near_axis_refresh_max_hold_s:.1f}s)"
                                )
                            if not near_stationary:
                                note = f"{note}; waiting for measured zero motion"
                            if near_axis_reject_reason and len(near_axis_refresh_candidates) >= near_axis_refresh_required_samples:
                                note = f"{note}; reject={near_axis_reject_reason}"
                            if (
                                near_axis_refresh_hold_since is None
                                and settle_elapsed > near_axis_refresh_settle_timeout_s
                            ):
                                raise RuntimeError(
                                    "near-field marker-axis refresh could not obtain a physically stationary window "
                                    f"within {near_axis_refresh_settle_timeout_s:.1f}s; success is fail-closed"
                                )
                            if (
                                near_axis_refresh_hold_since is not None
                                and sample_elapsed > near_axis_refresh_max_hold_s
                            ):
                                raise RuntimeError(
                                    "near-field marker-axis refresh did not stabilize before final docking "
                                    f"({near_axis_reject_reason or 'insufficient fresh stationary samples'}); "
                                    "success is fail-closed"
                                )
                    elif near_axis_refresh_count >= near_axis_refresh_max_count:
                        near_axis_refresh_hold_since = None
                        near_axis_sync_started_at = None

                    if manual_stage == "centerline":
                        if getattr(controller, "phase", None) in (DockPhase.RECOVERY_ALIGN, DockPhase.RECOVERY_REVERSE, DockPhase.ABORTED):
                            raise RuntimeError("centerline stage requested recovery/abort; stopped because stage recovery is disabled")
                        if getattr(controller, "phase", None) == DockPhase.YAW_ALIGN:
                            requested = VelocityCommand(0.0, 0.0)
                            stage_complete = True
                            stage_complete_phase = "STAGE_CENTERLINE_DONE"
                            lateral_now = visual.fused_lateral_m
                            stage_complete_message = (
                                "centerline-only complete: rotation centre reached tag normal axis"
                                + ("" if lateral_now is None else f" ({float(lateral_now)*1000.0:+.2f} mm)")
                                + "; yaw alignment was not executed"
                            )
                if detection is not None and dock_mode != "marker" and manual_stage not in {"yaw", "straight"}:
                    straight_recovery = bool(getattr(controller, "phase", None) == DockPhase.RECOVERY_REVERSE and requested.v < 0.0)
                    if not straight_recovery:
                        if bool(
                            (not manual_stage)
                            and getattr(controller, "phase", None) == DockPhase.CENTERLINE_TURN
                            and hasattr(controller, "centerline_current_heading_intercept")
                            and hasattr(controller, "latch_centerline_current_heading")
                        ):
                            intercept = controller.centerline_current_heading_intercept(visual)
                            if intercept is not None:
                                forward_to_axis_m, _target_axis_distance_m = intercept
                                projected_axis_margin_px = fov_guard.margin_after_straight_distance_detection(
                                    detection.t_camera_marker,
                                    float(cfg["tag_size_m"]),
                                    t_b_c,
                                    source.camera_matrix,
                                    (frame.shape[1], frame.shape[0]),
                                    float(forward_to_axis_m),
                                )
                                fov_params = getattr(fov_guard, "params", None)
                                soft_margin_px = float(getattr(fov_params, "soft_margin_px", 0.0))
                                hard_margin_px = float(getattr(fov_params, "hard_margin_px", 0.0))
                                reserve_extra_px = float(getattr(fov_params, "centerline_axis_reserve_extra_px", 0.0))
                                axis_reserve_trigger_px = soft_margin_px + max(0.0, reserve_extra_px)
                                if (
                                    projected_axis_margin_px <= axis_reserve_trigger_px
                                    and projected_axis_margin_px > hard_margin_px
                                    and controller.latch_centerline_current_heading(visual)
                                ):
                                    requested = controller.command(visual)
                                    note = (
                                        f"{note}; FOV-reserved turn exit -> straight "
                                        f"(axis margin {projected_axis_margin_px:.1f}px, "
                                        f"run {forward_to_axis_m:.2f}m)"
                                        if note else
                                        "FOV-reserved turn exit -> straight "
                                        f"(axis margin {projected_axis_margin_px:.1f}px, "
                                        f"run {forward_to_axis_m:.2f}m)"
                                    )
                        fov_result = fov_guard.filter_detection(
                            requested,
                            detection.t_camera_marker,
                            float(cfg["tag_size_m"]),
                            t_b_c,
                            source.camera_matrix,
                            (frame.shape[1], frame.shape[0]),
                            visual.v,
                            visual.omega,
                            params.max_linear_mps,
                            params.max_angular_rps,
                            params.max_linear_accel_mps2,
                            params.max_angular_accel_rps2,
                        )
                        before_fov = requested
                        requested = fov_result.command
                        fov_predicted_margin_px = float(fov_result.predicted_margin_px)
                        fov_guard_reason = str(fov_result.reason)
                        requested_mag = abs(before_fov.v) / max(params.max_linear_mps, 1e-6) + abs(before_fov.omega) / max(params.max_angular_rps, 1e-6)
                        guarded_mag = abs(requested.v) / max(params.max_linear_mps, 1e-6) + abs(requested.omega) / max(params.max_angular_rps, 1e-6)
                        hard_margin_px = float(getattr(getattr(fov_guard, "params", None), "hard_margin_px", 0.0))
                        # Treat a *current* hard-edge violation as emergency.
                        # A prediction-only "emergency" while the tag still has
                        # ample image margin must not force a phase-changing
                        # recovery turn.  Bad one-frame SEER velocity samples
                        # used to make predicted margins wildly negative even
                        # with ~170-230 px of real margin.  The FOV predictor is
                        # clamped as a first defence; this second gate prevents
                        # prediction noise from converting into a state-machine
                        # replan.  Prediction can still limit v/w through the
                        # ordinary guard result.
                        hard_fov = bool(
                            fov_result.limited
                            and fov_result.current_margin_px <= hard_margin_px
                        )
                        centerline_straight_through = bool(
                            (not manual_stage)
                            and fov_result.limited
                            and before_fov.v > 0.0
                            and getattr(controller, "phase", None) == DockPhase.CENTERLINE_DRIVE
                            and hasattr(controller, "centerline_forward_converges")
                            and controller.centerline_forward_converges(visual)
                        )
                        if centerline_straight_through:
                            # The current heading is already an intercept that
                            # reduces base-centre lateral error.  At the FOV
                            # boundary freeze yaw rather than steering/reversing
                            # for camera centring, and keep translating on the
                            # marker-axis geometry.  The 2026-09-04 run showed
                            # exactly this case: axis error improved from about
                            # -211 mm to -178 mm while the tag sat near the left
                            # edge.  FOV remains a ban on outward rotation, not
                            # a reason to discard a converging straight path.
                            # The generic soft-band guard is intentionally
                            # conservative and can choose v=0 while the current
                            # axis intercept is still safely recoverable.  Use
                            # the dedicated centreline guard here: it keeps the
                            # fastest hard-safe forward speed and preserves only
                            # the small inward FOV nudge requested by the servo.
                            straight_fov = fov_guard.filter_converging_straight_detection(
                                VelocityCommand(
                                    max(0.0, float(before_fov.v)),
                                    float(before_fov.omega),
                                ),
                                detection.t_camera_marker,
                                float(cfg["tag_size_m"]),
                                t_b_c,
                                source.camera_matrix,
                                (frame.shape[1], frame.shape[0]),
                                visual.v,
                                visual.omega,
                                params.max_linear_mps,
                                params.max_angular_rps,
                                params.max_linear_accel_mps2,
                                params.max_angular_accel_rps2,
                            )
                            requested = straight_fov.command
                            fov_predicted_margin_px = float(straight_fov.predicted_margin_px)
                            fov_guard_reason = str(straight_fov.reason)
                            note = (
                                f"{note}; FOV limit -> straight centerline intercept"
                                if note else
                                "FOV limit -> straight centerline intercept"
                            )
                        elif bool(
                            (not manual_stage)
                            and hard_fov
                            and getattr(controller, "phase", None) not in (
                                DockPhase.RECOVERY_ALIGN,
                                DockPhase.RECOVERY_REVERSE,
                                DockPhase.DOCKED,
                                DockPhase.ABORTED,
                            )
                            and hasattr(controller, "request_visibility_recovery")
                        ):
                            # Once the tag is at (or predicted through) the hard
                            # FOV margin, forward translation must stop now.  The
                            # old emergency branch could still pass nearly
                            # 0.10 m/s while the tag drifted past |du|=500 px.
                            # Use only the controller's bounded inward visibility
                            # recovery until the marker is safely back inside.
                            requested = controller.request_visibility_recovery(visual)
                            if requested.v > 0.0:
                                requested = VelocityCommand(0.0, requested.omega)
                            note = (
                                f"{note}; FOV hard-margin -> inward visibility recovery"
                                if note else
                                "FOV hard-margin -> inward visibility recovery"
                            )
                        elif bool(
                            (not manual_stage)
                            and fov_result.limited
                            and requested_mag > 0.08
                            and guarded_mag < 0.03
                            and getattr(controller, "phase", None) == DockPhase.CENTERLINE_TURN
                        ):
                            # The marker has reached the camera-safe yaw limit.
                            # Do not reverse or rotate back toward image centre.
                            # Continue the planned marker-axis intercept by
                            # translating from this safe heading immediately.
                            controller.phase = DockPhase.CENTERLINE_DRIVE
                            requested = controller.command(visual)
                            drive_guard = fov_guard.filter_detection(
                                requested,
                                detection.t_camera_marker,
                                float(cfg["tag_size_m"]),
                                t_b_c,
                                source.camera_matrix,
                                (frame.shape[1], frame.shape[0]),
                                visual.v,
                                visual.omega,
                                params.max_linear_mps,
                                params.max_angular_rps,
                                params.max_linear_accel_mps2,
                                params.max_angular_accel_rps2,
                            )
                            requested = VelocityCommand(max(0.0, float(drive_guard.command.v)), 0.0)
                            note = f"{note}; FOV turn limit -> centerline drive" if note else "FOV turn limit -> centerline drive"
                        elif bool((not manual_stage) and fov_result.limited and requested_mag > 0.08 and guarded_mag < 0.03 and getattr(controller, "phase", None) not in (DockPhase.RECOVERY_ALIGN, DockPhase.RECOVERY_REVERSE, DockPhase.DOCKED, DockPhase.ABORTED) and hasattr(controller, "request_visibility_recovery")):
                            requested = controller.request_visibility_recovery(visual)
                            note = f"{note}; FOV stall -> visibility-safe replan (no reverse)" if note else "FOV stall -> visibility-safe replan (no reverse)"
                        elif fov_result.limited:
                            note = f"{note}; {fov_result.reason}" if note else fov_result.reason
                # Narrow-passage blocked-turn escape.  SEER's BLOCKED flag is
                # still fail-closed by default; the only exception is a
                # direction-specific in-place-turn blockage where *fresh*
                # LiDAR proves the forward corridor is clear.  In that case we
                # temporarily replace the turn with a very slow straight creep
                # to create sweep room, then hand control back to the ordinary
                # marker-axis controller as soon as the leading corners clear.
                block_now = bool(getattr(vehicle, "_blocked", False))
                allow_blocked_escape = False
                sweep_clearance_m = math.inf
                sweep_zone = ""
                sweep_x_m: float | None = None
                sweep_y_m: float | None = None
                now_narrow = time.monotonic()
                if abs(float(requested.omega)) >= narrow_turn_min_omega and abs(float(requested.v)) <= narrow_turn_max_linear:
                    narrow_last_turn_omega = float(requested.omega)
                    narrow_last_turn_mono = now_narrow
                recent_turn_omega = (
                    narrow_last_turn_omega
                    if narrow_last_turn_mono is not None
                    and now_narrow - narrow_last_turn_mono <= narrow_turn_memory_s
                    else 0.0
                )
                reference_turn_omega = (
                    narrow_escape_turn_omega
                    if narrow_escape_active and abs(narrow_escape_turn_omega) >= narrow_turn_min_omega
                    else (
                        float(requested.omega)
                        if abs(float(requested.omega)) >= narrow_turn_min_omega
                        else recent_turn_omega
                    )
                )
                if abs(reference_turn_omega) >= narrow_turn_min_omega:
                    sweep_clearance_m, sweep_zone, sweep_x_m, sweep_y_m = _turn_sweep_obstacle(
                        lidar_chassis, reference_turn_omega
                    )

                # SEER can assert BLOCKED for an in-place turn even when the
                # turn-leading LiDAR corner has no return inside the local
                # sweep probe (reported here as +inf).  Requiring a finite
                # corner hit made the intended "creep forward, then retry the
                # turn" recovery impossible in exactly that case.  A missing
                # sweep hit is safe to treat as open *only* while fresh LiDAR
                # independently proves the straight-ahead chassis corridor is
                # clear; all of the existing distance/time/attempt bounds stay
                # unchanged.
                sweep_blocks_turn = bool(
                    (not math.isfinite(sweep_clearance_m))
                    or sweep_clearance_m <= narrow_corner_trigger_m
                )
                turn_block_candidate = bool(
                    narrow_enabled
                    and live
                    and not manual_stage
                    and lidar_fresh_for_clearance
                    and block_now
                    and abs(float(requested.v)) <= narrow_turn_max_linear
                    # Use the current turn command when present, otherwise a
                    # short memory of the immediately preceding turn.  BLOCKED
                    # often zeroes requested omega one frame before this layer
                    # sees the flag; without memory the forward escape randomly
                    # fails to start.
                    and abs(float(reference_turn_omega)) >= narrow_turn_min_omega
                    and sweep_blocks_turn
                    and math.isfinite(lidar_chassis.forward_m)
                    and lidar_chassis.forward_m >= narrow_forward_min_m
                    and narrow_escape_attempt_count < narrow_escape_max_attempts
                    and narrow_escape_total_distance_m < narrow_escape_max_total_distance_m - 0.005
                )
                if turn_block_candidate and not narrow_escape_active:
                    narrow_escape_active = True
                    narrow_escape_attempt_count += 1
                    narrow_escape_turn_omega = float(reference_turn_omega)
                    narrow_escape_started_mono = time.monotonic()
                    narrow_escape_start_map_pose = seer_map_pose
                    narrow_escape_start_sweep_clearance_m = float(sweep_clearance_m)
                    narrow_escape_clearance_gain_m = 0.0
                    narrow_escape_clear_since = None
                    narrow_escape_zone = sweep_zone

                if block_now:
                    # Prefer the turn-leading corner when available; otherwise
                    # display the nearest chassis obstacle from the same LiDAR.
                    if sweep_zone and sweep_x_m is not None and sweep_y_m is not None:
                        block_marker_zone = sweep_zone
                        block_marker_x_m = float(sweep_x_m)
                        block_marker_y_m = float(sweep_y_m)
                    elif lidar_chassis.nearest_zone:
                        block_marker_zone = lidar_chassis.nearest_zone
                        block_marker_x_m = lidar_chassis.nearest_x_m
                        block_marker_y_m = lidar_chassis.nearest_y_m
                    block_marker_updated_mono = time.monotonic()

                narrow_escape_distance_m = 0.0
                narrow_escape_elapsed_s = 0.0
                if narrow_escape_active:
                    narrow_escape_elapsed_s = (
                        0.0 if narrow_escape_started_mono is None
                        else max(0.0, time.monotonic() - narrow_escape_started_mono)
                    )
                    if narrow_escape_start_map_pose is not None and seer_map_pose is not None:
                        narrow_escape_distance_m = math.hypot(
                            float(seer_map_pose[0]) - float(narrow_escape_start_map_pose[0]),
                            float(seer_map_pose[1]) - float(narrow_escape_start_map_pose[1]),
                        )
                    sweep_clearance_m, sweep_zone, sweep_x_m, sweep_y_m = _turn_sweep_obstacle(
                        lidar_chassis, narrow_escape_turn_omega
                    )
                    if sweep_zone:
                        narrow_escape_zone = sweep_zone

                    if (
                        math.isfinite(sweep_clearance_m)
                        and math.isfinite(narrow_escape_start_sweep_clearance_m)
                    ):
                        narrow_escape_clearance_gain_m = max(
                            0.0, float(sweep_clearance_m - narrow_escape_start_sweep_clearance_m)
                        )
                    remaining_total_escape_m = max(
                        0.0, narrow_escape_max_total_distance_m - narrow_escape_total_distance_m
                    )
                    episode_max_distance_m = min(narrow_escape_max_distance_m, remaining_total_escape_m)
                    escape_limits_ok = bool(
                        lidar_fresh_for_clearance
                        and math.isfinite(lidar_chassis.forward_m)
                        and lidar_chassis.forward_m >= narrow_forward_min_m
                        and narrow_escape_elapsed_s <= narrow_escape_max_time_s
                        and narrow_escape_distance_m <= episode_max_distance_m
                        and episode_max_distance_m >= narrow_escape_min_distance_m
                    )
                    # Resume the turn only after a real micro-advance and either
                    # a measurable improvement in the blocked sweep corner or a
                    # comfortably clear absolute corner.  Merely switching to a
                    # forward command can clear SEER's direction-specific BLOCKED
                    # flag, so ``not block_now`` alone is intentionally not enough.
                    corners_released = bool(
                        not block_now
                        and narrow_escape_distance_m >= narrow_escape_min_distance_m
                        and (
                            narrow_escape_clearance_gain_m >= narrow_escape_min_clearance_gain_m
                            or (
                                math.isfinite(sweep_clearance_m)
                                and sweep_clearance_m >= narrow_corner_release_m
                            )
                            # With fresh LiDAR, +inf means there is no return in
                            # the turn-leading sweep region.  Once BLOCKED has
                            # cleared and the minimum forward creep has actually
                            # happened, that is enough room to hand control back
                            # to the original rotation command.
                            or not math.isfinite(sweep_clearance_m)
                        )
                    )
                    if corners_released:
                        narrow_escape_clear_since = narrow_escape_clear_since or time.monotonic()
                    else:
                        narrow_escape_clear_since = None
                    release_ready = bool(
                        narrow_escape_clear_since is not None
                        and time.monotonic() - narrow_escape_clear_since >= narrow_release_hold_s
                    )

                    if release_ready:
                        narrow_escape_total_distance_m = min(
                            narrow_escape_max_total_distance_m,
                            narrow_escape_total_distance_m + narrow_escape_distance_m,
                        )
                        narrow_escape_active = False
                        narrow_escape_turn_omega = 0.0
                        narrow_escape_started_mono = None
                        narrow_escape_start_map_pose = None
                        narrow_escape_start_sweep_clearance_m = math.inf
                        narrow_escape_clear_since = None
                        note = (
                            f"{note}; narrow passage clear -> resume marker-axis steering"
                            if note else
                            "narrow passage clear -> resume marker-axis steering"
                        )
                    elif escape_limits_ok:
                        # Straight first: moving the rotation centre forward
                        # opens LEFT_FRONT+RIGHT_REAR for a right turn (and the
                        # mirrored pair for a left turn).  Do not keep rotating
                        # against the obstacle while space is being created.
                        requested = VelocityCommand(narrow_escape_forward_mps, 0.0)
                        allow_blocked_escape = True
                        note = (
                            f"{note}; NARROW ESCAPE {narrow_escape_zone or '-'} "
                            f"clear={sweep_clearance_m:.3f}m gain={narrow_escape_clearance_gain_m:.3f}m "
                            f"front={lidar_chassis.forward_m:.3f}m advance={narrow_escape_distance_m:.3f}m "
                            f"try={narrow_escape_attempt_count}/{narrow_escape_max_attempts}"
                            if note else
                            f"NARROW ESCAPE {narrow_escape_zone or '-'} "
                            f"clear={sweep_clearance_m:.3f}m gain={narrow_escape_clearance_gain_m:.3f}m "
                            f"front={lidar_chassis.forward_m:.3f}m advance={narrow_escape_distance_m:.3f}m "
                            f"try={narrow_escape_attempt_count}/{narrow_escape_max_attempts}"
                        )
                    else:
                        # No fresh forward-safe corridor or the bounded creep
                        # budget was exhausted.  Stop this micro-advance rather
                        # than trying to squeeze through blindly.  If SEER is
                        # still BLOCKED the ordinary hard-stop path below owns
                        # the robot; if it cleared, the next fresh frame may
                        # re-plan but cannot exceed the total escape budget.
                        narrow_escape_total_distance_m = min(
                            narrow_escape_max_total_distance_m,
                            narrow_escape_total_distance_m + narrow_escape_distance_m,
                        )
                        narrow_escape_active = False
                        narrow_escape_turn_omega = 0.0
                        narrow_escape_started_mono = None
                        narrow_escape_start_map_pose = None
                        narrow_escape_start_sweep_clearance_m = math.inf
                        narrow_escape_clear_since = None
                        requested = VelocityCommand(0.0, 0.0)
                        note = (
                            f"{note}; narrow escape budget/clearance stop"
                            if note else "narrow escape budget/clearance stop"
                        )

                if (
                    block_marker_updated_mono is not None
                    and time.monotonic() - block_marker_updated_mono > narrow_block_marker_hold_s
                    and not block_now
                    and not narrow_escape_active
                ):
                    block_marker_x_m = None
                    block_marker_y_m = None
                    block_marker_zone = ""
                    block_marker_updated_mono = None

                safety_state = fused or DockState(visual.base_distance_m, 0.0, 0.0, visual.v, visual.omega)
                safe_vehicle, safe_reason = _vehicle_safety(
                    vehicle,
                    stale_after_s=status_timeout_s,
                    disconnect_grace_s=state_disconnect_grace_s,
                    allow_blocked=allow_blocked_escape,
                )
                if block_now:
                    if blocked_since_mono is None:
                        blocked_since_mono = time.monotonic()
                        blocked_event_count += 1
                else:
                    blocked_since_mono = None
                # Marker mode uses PnP (not RealSense ROI clearance) for docking;
                # the application-level depth ROI stop is not applied. The
                # independent vehicle safety, tag watchdog and motor gates stay.
                marker_guard_clearance_m = _application_depth_roi_clearance(clearance_m, dock_mode)
                safe_command = safety.filter(requested, safety_state, lidar_clearance_m=marker_guard_clearance_m, emergency_stop=(live and not safe_vehicle), now=now)
                if visual_stop_task is not None and not visual_stop_task.done():
                    # The stop request still owns the CONTROL stream.  Keep
                    # evaluating fresh camera/LiDAR geometry, but do not queue a
                    # non-zero motion behind the stop.  Once the stop finishes,
                    # the next fresh frame can resume the controller normally.
                    safe_command = VelocityCommand(0.0, 0.0)
                    target_cmd = safe_command
                    note = (
                        f"{note}; visual-loss stop pending; camera tracking continues"
                        if note else
                        "visual-loss stop pending; camera tracking continues"
                    )
                target_cmd = safe_command
                tag_timed_out = now - safety.last_tag_time > safety.tag_timeout_s
                obstacle_stop = bool(math.isfinite(marker_guard_clearance_m) and marker_guard_clearance_m < safety.obstacle_stop_m and requested.v > 0.0)
                hard_stop = bool(live and (not safe_vehicle or tag_timed_out or obstacle_stop))
                if hard_stop:
                    entering_hard_stop = not hard_stop_latched
                    hard_stop_latched = True
                    hard_stop_clear_since = None
                    control_recovery_next_probe_mono = 0.0
                    consecutive_motion_ack_timeouts = 0
                    next_motion_tx_mono = 0.0
                    last_live_sent_cmd = VelocityCommand(0.0, 0.0)
                    motion_tx_deferred = False
                    smoother.reset()
                    sent_cmd = VelocityCommand(0.0, 0.0)
                    stop_reason = safe_reason if not safe_vehicle else ('tag timeout' if tag_timed_out else 'depth obstacle')
                    note = f"{note}; HARD STOP {stop_reason}" if note else f"HARD STOP {stop_reason}"
                    # blocked가 유지되는 동안 카메라 주기마다 API 2000을 반복하면
                    # CONTROL 포트가 자체 정지 응답으로 포화될 수 있다. 첫 진입에서
                    # 한 번만 정지하고 이후에는 0속도 latch를 유지한다.
                    if entering_hard_stop:
                        if motion_io_task is not None and not motion_io_task.done():
                            motion_io_abort_requested = True
                            motion_io_abort_reason = "safety_stop"
                            if _abort_docking_control_transport(vehicle):
                                motion_io_abort_count += 1
                            motion_io_task.cancel()
                        stop_result = await _safe_stop(vehicle)
                        if "failed" in stop_result.lower() or "timeout" in stop_result.lower():
                            control_recovery_last_error = stop_result
                    if dock_mode == "marker" and blocked_since_mono is not None and time.monotonic() - blocked_since_mono > 2.0:
                        raise RuntimeError("marker crawl blocked by robot/safety scanner; verify vendor-approved docking protection-zone setting, never force motion")
                    if manual_stage:
                        raise RuntimeError(
                            f"manual stage stopped by safety ({stop_reason}); automatic recovery is disabled"
                        )
                elif live and hard_stop_latched:
                    safe_vehicle, _ = _vehicle_safety(
                        vehicle,
                        stale_after_s=status_timeout_s,
                        disconnect_grace_s=state_disconnect_grace_s,
                    )
                    stationary = safe_vehicle and abs(float(getattr(vehicle, "_vx", 0.0) or 0.0)) <= 0.01 and abs(float(getattr(vehicle, "_w", 0.0) or 0.0)) <= 0.02
                    if stationary:
                        hard_stop_clear_since = hard_stop_clear_since or time.monotonic()
                    else:
                        hard_stop_clear_since = None
                    clear_for = 0.0 if hard_stop_clear_since is None else time.monotonic() - hard_stop_clear_since
                    sent_cmd = VelocityCommand(0.0, 0.0)
                    if clear_for >= clear_hold_s:
                        probe_now = time.monotonic()
                        if probe_now >= control_recovery_next_probe_mono:
                            probe_ok, probe_detail, probe_response = await _zero_control_probe(
                                vehicle, timeout_s=control_recovery_probe_timeout_s
                            )
                            control_recovery_next_probe_mono = probe_now + control_recovery_probe_interval_s
                            if probe_ok:
                                hard_stop_latched = False
                                hard_stop_clear_since = None
                                control_recovery_error_count = 0
                                control_recovery_last_error = ""
                                consecutive_motion_ack_timeouts = 0
                                last_live_sent_cmd = VelocityCommand(0.0, 0.0)
                                next_motion_tx_mono = 0.0
                                motion_tx_deferred = False
                                last_motion_response = probe_response
                                last_motion_error = ""
                                smoother.reset()
                                note = f"{note}; safety clear, {probe_detail}" if note else f"safety clear, {probe_detail}"
                            else:
                                control_recovery_error_count += 1
                                control_recovery_last_error = probe_detail
                                last_motion_error = probe_detail
                                note = f"{note}; safety clear but {probe_detail}" if note else f"safety clear but {probe_detail}"
                                if control_recovery_error_count >= max_control_recovery_errors:
                                    raise RuntimeError(
                                        f"CONTROL recovery failed {control_recovery_error_count} times after safety stop: {probe_detail}"
                                    )
                        else:
                            note = f"{note}; safety clear, CONTROL recovery probe waiting" if note else "safety clear, CONTROL recovery probe waiting"
                    else:
                        note = f"{note}; safety clear hold {clear_for:.2f}/{clear_hold_s:.2f}s" if note else f"safety clear hold {clear_for:.2f}/{clear_hold_s:.2f}s"
                if not hard_stop_latched:
                    smoothed_cmd = smoother.apply(safe_command, dt)
                    # Hard outgoing angular cap for marker approach: 1 degree/s.
                    # Apply after smoothing too, so a stale command cannot exceed it.
                    if dock_mode == "marker":
                        one_deg_s_rps = math.radians(1.0)
                        smoothed_cmd = VelocityCommand(
                            smoothed_cmd.v,
                            max(-one_deg_s_rps, min(one_deg_s_rps, smoothed_cmd.omega)),
                        )
                    if marker_near_speed_guard is not None:
                        # Clamp the actual outgoing command too: the smoother
                        # may still hold a faster value from an earlier frame.
                        smoothed_cmd = VelocityCommand(
                            marker_near_speed_guard.limit_speed(smoothed_cmd.v),
                            smoothed_cmd.omega,
                        )
                        smoother.current_v = smoothed_cmd.v
                    if mode5_final:
                        from .two_stage_docking import limit_command
                        smoothed_cmd = limit_command(smoothed_cmd, mode5_speed_cap,
                            ready=bool(two_stage_guard()), requested=safe_command)
                        smoother.current_v = smoothed_cmd.v
                        smoother.current_omega = smoothed_cmd.omega
                    if mode6_probe and mode6_trigger_latched:
                        smoothed_cmd = VelocityCommand(0., 0.)
                        smoother.reset()
                    sent_cmd = smoothed_cmd
                    motion_tx_deferred = False
                    if live:
                        tx_now = time.monotonic()
                        cmd_zero = (
                            abs(smoothed_cmd.v) <= smoother.linear_zero_epsilon_mps
                            and abs(smoothed_cmd.omega) <= smoother.angular_zero_epsilon_rps
                        )
                        last_cmd_zero = (
                            abs(last_live_sent_cmd.v) <= smoother.linear_zero_epsilon_mps
                            and abs(last_live_sent_cmd.omega) <= smoother.angular_zero_epsilon_rps
                        )
                        # CONTROL ACK/reconnect must never block RealSense +
                        # AprilTag processing.  One request is allowed in flight;
                        # the camera loop polls its completion and keeps running.
                        # If the ACK exceeds the soft timeout, abort only the
                        # CONTROL stream and cancel the request in background so
                        # the next request uses SeerPortConnection's normal
                        # reconnect path.  The API2010 dead-man remains the motion
                        # safety backstop while STATE safety is checked every frame.
                        if motion_io_task is not None and not motion_io_task.done():
                            pending_zero = (
                                abs(motion_io_cmd.v) <= smoother.linear_zero_epsilon_mps
                                and abs(motion_io_cmd.omega) <= smoother.angular_zero_epsilon_rps
                            )
                            if cmd_zero and not pending_zero and not motion_io_abort_requested:
                                motion_io_abort_requested = True
                                motion_io_abort_reason = "zero_preempt"
                                if _abort_docking_control_transport(vehicle):
                                    motion_io_abort_count += 1
                                motion_io_task.cancel()
                            elif (marker_near_speed_guard is not None
                                  and marker_near_speed_guard.active
                                  and motion_io_cmd.v > marker_near_speed_guard.cap_mps + 1e-12
                                  and not motion_io_abort_requested):
                                # A faster pre-near command may already have
                                # reached the AMR while its ACK is pending.
                                # Cancelling its TCP wait alone cannot stop
                                # that lease. Stop before resuming the crawl.
                                motion_io_abort_requested = True
                                motion_io_abort_reason = "near_speed_preempt"
                                if _abort_docking_control_transport(vehicle):
                                    motion_io_abort_count += 1
                                motion_io_task.cancel()
                                visual_stop_started_mono = tx_now
                                visual_stop_reason = "near_speed_preempt"
                                visual_stop_task = asyncio.create_task(_safe_stop(vehicle, verify_response=True))
                                smoother.reset()
                                smoothed_cmd = VelocityCommand(0.0, 0.0)
                                sent_cmd = smoothed_cmd
                                last_live_sent_cmd = smoothed_cmd
                                next_motion_tx_mono = 0.0
                            elif (
                                motion_io_started_mono is not None
                                and tx_now - motion_io_started_mono >= motion_ack_timeout_s
                                and not motion_io_abort_requested
                            ):
                                pending_age_s = tx_now - motion_io_started_mono
                                state_confirmed, actual_v, actual_w = _motion_command_observed_in_state(
                                    vehicle, motion_io_cmd
                                )
                                if safe_vehicle and pending_age_s < motion_ack_state_confirm_extension_s:
                                    # The latest STATE link is healthy, so a late CONTROL ACK
                                    # is not allowed to create a stop/reconnect pulse.  Keep
                                    # the in-flight request alive through the bounded extension
                                    # and let the longer API2010 dead-man bridge the ACK jitter.
                                    # Exact vx/w confirmation is useful telemetry, but it is
                                    # not required for tiny low-speed commands whose measured
                                    # velocity can sit below the confirmation threshold.
                                    if state_confirmed:
                                        last_control_transport_ok_mono = tx_now
                                    note = (
                                        f"{note}; CONTROL ACK delayed; STATE healthy "
                                        f"confirm={'yes' if state_confirmed else 'pending'} "
                                        f"vx={actual_v:.3f} w={actual_w:.4f}"
                                        if note else
                                        f"CONTROL ACK delayed; STATE healthy "
                                        f"confirm={'yes' if state_confirmed else 'pending'} "
                                        f"vx={actual_v:.3f} w={actual_w:.4f}"
                                    )
                                else:
                                    motion_io_abort_requested = True
                                    motion_io_abort_reason = "ack_soft_timeout"
                                    motion_io_soft_timeout_count += 1
                                    if _abort_docking_control_transport(vehicle):
                                        motion_io_abort_count += 1
                                    motion_io_task.cancel()
                                    note = (
                                        f"{note}; CONTROL ACK soft-timeout -> detached background reconnect"
                                        if note else
                                        "CONTROL ACK soft-timeout -> detached background reconnect"
                                    )

                        if motion_io_task is not None and motion_io_task.done():
                            completed_cmd = motion_io_cmd
                            completed_abort_reason = motion_io_abort_reason
                            completed_aborted = motion_io_abort_requested
                            motion_exc: BaseException | None = None
                            try:
                                last_motion_response = motion_io_task.result()
                            except asyncio.CancelledError as exc:
                                motion_exc = exc
                            except Exception as exc:
                                motion_exc = exc

                            motion_io_task = None
                            motion_io_started_mono = None
                            motion_io_abort_requested = False
                            motion_io_abort_reason = ""

                            if motion_exc is None:
                                last_live_sent_cmd = completed_cmd
                                consecutive_motion_ack_timeouts = 0
                                last_motion_error = ""
                                control_recovery_error_count = 0
                                control_recovery_last_error = ""
                                last_control_transport_ok_mono = time.monotonic()
                            elif completed_aborted and completed_abort_reason in {
                                "zero_preempt",
                                "safety_stop",
                                "near_speed_preempt",
                            }:
                                # A newer zero command or an explicit safety
                                # stop intentionally aborts/cancels the in-flight
                                # API2010 request.  The task can therefore finish
                                # as CancelledError (whose message is empty) or as
                                # a socket exception caused by transport.abort().
                                # Neither is a CONTROL protocol failure: the
                                # safety-stop branch has already latched zero and
                                # issued API2000, while zero_preempt must send the
                                # newer zero command as soon as the old request
                                # has unwound.
                                next_motion_tx_mono = 0.0
                                if completed_abort_reason == "safety_stop":
                                    sent_cmd = VelocityCommand(0.0, 0.0)
                                    last_live_sent_cmd = VelocityCommand(0.0, 0.0)
                            elif completed_aborted and completed_abort_reason == "ack_soft_timeout":
                                consecutive_motion_ack_timeouts += 1
                                control_recovery_error_count = consecutive_motion_ack_timeouts
                                last_motion_error = "CONTROL ACK soft timeout"
                                control_recovery_last_error = last_motion_error
                                state_confirmed, actual_v, actual_w = _motion_command_observed_in_state(
                                    vehicle, completed_cmd
                                )
                                if state_confirmed:
                                    last_control_transport_ok_mono = time.monotonic()
                                    if manual_stage:
                                        manual_state_confirmed_count += 1
                                transport_gap_s = max(
                                    0.0, time.monotonic() - last_control_transport_ok_mono
                                )
                                grace_s = (
                                    manual_control_loss_grace_s
                                    if manual_stage else
                                    automatic_control_loss_grace_s
                                )
                                if transport_gap_s < grace_s:
                                    next_motion_tx_mono = 0.0
                                    last_live_sent_cmd = completed_cmd
                                    detail = (
                                        f"CONTROL ACK timeout x{consecutive_motion_ack_timeouts} tolerated; "
                                        f"gap={transport_gap_s:.2f}/{grace_s:.2f}s; "
                                        f"STATE confirm={'yes' if state_confirmed else 'no'} "
                                        f"vx={actual_v:.3f} w={actual_w:.4f}"
                                    )
                                    note = f"{note}; {detail}" if note else detail
                                else:
                                    smoother.reset()
                                    sent_cmd = VelocityCommand(0.0, 0.0)
                                    last_live_sent_cmd = VelocityCommand(0.0, 0.0)
                                    raise RuntimeError(
                                        f"CONTROL transport unavailable for {transport_gap_s:.2f}s "
                                        f"(grace {grace_s:.2f}s); API2010 dead-man stopped motion"
                                    )
                            else:
                                last_motion_error = f"{type(motion_exc).__name__}: {motion_exc}"
                                control_recovery_last_error = last_motion_error
                                control_recovery_error_count += 1
                                consecutive_motion_ack_timeouts = 0
                                transient_transport = isinstance(
                                    motion_exc, (TimeoutError, ConnectionError, OSError)
                                )
                                transport_gap_s = max(
                                    0.0, time.monotonic() - last_control_transport_ok_mono
                                )
                                grace_s = (
                                    manual_control_loss_grace_s
                                    if manual_stage else
                                    automatic_control_loss_grace_s
                                )
                                if transient_transport and transport_gap_s < grace_s:
                                    next_motion_tx_mono = 0.0
                                    detail = (
                                        f"CONTROL transport {type(motion_exc).__name__} tolerated; "
                                        f"gap={transport_gap_s:.2f}/{grace_s:.2f}s"
                                    )
                                    note = f"{note}; {detail}" if note else detail
                                else:
                                    smoother.reset()
                                    sent_cmd = VelocityCommand(0.0, 0.0)
                                    last_live_sent_cmd = VelocityCommand(0.0, 0.0)
                                    if manual_stage:
                                        raise RuntimeError(
                                            f"manual stage CONTROL motion error; stopped with no recovery: "
                                            f"{last_motion_error}"
                                        )
                                    raise RuntimeError(
                                        f"CONTROL motion transport/protocol failure: {last_motion_error}"
                                    )

                        should_send_motion = bool(
                            motion_io_task is None
                            and visual_stop_task is None
                            and (
                                tx_now >= next_motion_tx_mono
                                or (cmd_zero and not last_cmd_zero)
                            )
                        )
                        if should_send_motion:
                            motion_io_cmd = smoothed_cmd
                            motion_io_started_mono = tx_now
                            motion_io_abort_requested = False
                            motion_io_abort_reason = ""
                            motion_io_task = asyncio.create_task(
                                vehicle.control.drive_native(
                                    vx_mps=smoothed_cmd.v,
                                    vy_mps=0.0,
                                    w_rad_s=smoothed_cmd.omega,
                                    duration_ms=motion_duration_ms,
                                )
                            )
                            last_live_sent_cmd = smoothed_cmd
                            last_motion_dispatch_v_mps = smoothed_cmd.v
                            last_motion_dispatch_w_rps = smoothed_cmd.omega
                            last_motion_dispatch_mono = tx_now
                            sent_cmd = smoothed_cmd
                            next_motion_tx_mono = tx_now + motion_tx_interval_s
                            motion_tx_deferred = False
                        elif motion_io_task is not None:
                            sent_cmd = last_live_sent_cmd
                            motion_tx_deferred = True
            else:
                # 실물 로그에서 한두 frame의 depth/PnP mismatch마다 API2000을
                # 보내며 회전이 뚝뚝 끊겼다. 0.20초 이내의 짧은 visual miss는
                # 새 non-zero 명령을 보내지 않고 기존 API2010 duration dead-man이
                # 자연 만료되도록 둔다. 지속 miss만 한 번 정지시킨다.
                visual_gap_s = float("inf") if last_visual_valid_mono is None else max(0.0, time.monotonic() - last_visual_valid_mono)

                # Manual stage startup is special: before the first valid pose
                # exists, ``visual_gap_s`` is infinite.  The previous build
                # interpreted that as an immediate loss and failed on the very
                # first camera frame.  Wait stationary for initial acquisition;
                # once a pose has been acquired at least once, any later loss
                # still follows the strict no-recovery stage policy below.
                if manual_stage and not stage_pose_acquired_once:
                    stage_waiting_for_pose = True
                    acquire_elapsed_s = max(0.0, time.monotonic() - stage_pose_wait_started_mono)
                    smoother.reset()
                    sent_cmd = VelocityCommand(0.0, 0.0)
                    last_live_sent_cmd = VelocityCommand(0.0, 0.0)
                    motion_tx_deferred = False
                    note = (
                        f"waiting for initial tag/axis pose "
                        f"{acquire_elapsed_s:.1f}/{stage_initial_pose_timeout_s:.1f}s; robot held stationary"
                    )
                    if acquire_elapsed_s > stage_initial_pose_timeout_s:
                        if live and not no_visual_stop_sent:
                            await _safe_stop(vehicle)
                            no_visual_stop_sent = True
                        raise RuntimeError(
                            f"manual stage could not acquire a valid tag/axis pose within "
                            f"{stage_initial_pose_timeout_s:.1f}s; stopped with automatic recovery disabled"
                        )
                elif manual_stage and stage_pose_acquired_once:
                    if visual_gap_s <= stage_visual_command_hold_s:
                        # Short camera/tag-axis dropout: do not inject a stop
                        # pulse.  No new motion packet is sent; the last API2010
                        # command simply remains active under its short dead-man
                        # duration while the tracker gets the next good frame.
                        stage_pose_reacquiring = False
                        sent_cmd = last_live_sent_cmd
                        target_cmd = last_live_sent_cmd
                        motion_tx_deferred = True
                        note = (
                            f"manual stage transient pose gap {visual_gap_s:.2f}/"
                            f"{stage_visual_command_hold_s:.2f}s; holding last dead-man command"
                        )
                    else:
                        # Longer loss: stop once and wait stationary for pose
                        # reacquisition.  This is NOT automatic motion recovery.
                        stage_pose_reacquiring = True
                        smoother.reset()
                        sent_cmd = VelocityCommand(0.0, 0.0)
                        target_cmd = VelocityCommand(0.0, 0.0)
                        if live and not no_visual_stop_sent:
                            stop_result = await _safe_stop(vehicle)
                            last_live_sent_cmd = VelocityCommand(0.0, 0.0)
                            next_motion_tx_mono = 0.0
                            consecutive_motion_ack_timeouts = 0
                            motion_tx_deferred = False
                            no_visual_stop_sent = True
                            note = (
                                f"manual stage pose lost {visual_gap_s:.2f}s; stopped in place and "
                                f"waiting for reacquisition ({stop_result})"
                            )
                        else:
                            note = (
                                f"manual stage pose lost {visual_gap_s:.2f}/"
                                f"{stage_visual_reacquire_timeout_s:.2f}s; waiting stationary for reacquisition"
                            )
                        if visual_gap_s > stage_visual_reacquire_timeout_s:
                            raise RuntimeError(
                                f"manual stage could not reacquire valid tag/axis pose within "
                                f"{stage_visual_reacquire_timeout_s:.1f}s; stopped in place with "
                                "automatic motion recovery disabled"
                            )
                elif visual_gap_s > control_visual_grace_s:
                    smoother.reset()
                    target_cmd = VelocityCommand(0.0, 0.0)
                    sent_cmd = VelocityCommand(0.0, 0.0)
                    last_live_sent_cmd = VelocityCommand(0.0, 0.0)
                    next_motion_tx_mono = 0.0
                    motion_tx_deferred = False
                    if live and not no_visual_stop_sent and visual_stop_task is None:
                        # Do not await API2000 here.  The 2026-09-04 run showed
                        # 1.1-1.3 s camera-loop gaps when a PnP/depth mismatch
                        # crossed the visual grace period and this synchronous
                        # stop waited on the same unhealthy CONTROL transport.
                        # Cancel/abort any in-flight API2010, launch the stop in
                        # background, and keep reading fresh camera frames.  The
                        # existing API2010 duration dead-man plus the background
                        # API2000 preserve fail-closed motion during reacquisition.
                        if motion_io_task is not None and not motion_io_task.done():
                            motion_io_abort_requested = True
                            motion_io_abort_reason = "zero_preempt"
                            if _abort_docking_control_transport(vehicle):
                                motion_io_abort_count += 1
                            motion_io_task.cancel()
                        visual_stop_started_mono = time.monotonic()
                        visual_stop_reason = "visual_gap"
                        visual_stop_task = asyncio.create_task(_safe_stop(vehicle))
                        consecutive_motion_ack_timeouts = 0
                        no_visual_stop_sent = True
                        note = (
                            f"{note}; visual gap {visual_gap_s:.2f}s -> background API2000 stop; camera tracking continues"
                            if note else
                            f"visual gap {visual_gap_s:.2f}s -> background API2000 stop; camera tracking continues"
                        )

            phase = _phase_name(controller)
            if dock_mode == "marker":
                phase = "MARKER_FORWARD_CREEP"
            if world_axis_lock_enabled and not world_axis_locked:
                phase = (
                    f"MANUAL_{manual_stage.upper()}_WORLD_AXIS_LOCK"
                    if manual_stage else "WORLD_AXIS_LOCK"
                )
            elif manual_stage:
                phase = (
                    f"MANUAL_{manual_stage.upper()}_WAIT_POSE"
                    if stage_waiting_for_pose and not stage_pose_acquired_once
                    else (
                        f"MANUAL_{manual_stage.upper()}_REACQUIRE_POSE"
                        if stage_pose_reacquiring
                        else f"MANUAL_{manual_stage.upper()}"
                    )
                )
            wheels = differential_wheel_values(sent_cmd, wheel_radius_m, track_width_m)
            motor_left_rpm = wheels.left_rpm * reduction_ratio
            motor_right_rpm = wheels.right_rpm * reduction_ratio
            control_health = _control_port_health(vehicle)
            # Four-corner ROI geometry can estimate X/Z for *diagnostics* when
            # PnP fails. This does not estimate yaw and NEVER enters the motor
            # command, PASS, or the taught-target comparison gate.
            marker_roi_approx = None
            if mode3_optical_hold and raw_detection is not None:
                marker_roi_approx = estimate_roi_center_xz(
                    raw_detection.corners_px, source.camera_matrix, float(cfg["tag_size_m"]))
            marker_roi_dx_mm = (
                None if marker_roi_approx is None or taught_target is None else
                round(1000.0 * (marker_roi_approx["x_m"] - float(taught_target["x_m"])), 2)
            )
            marker_roi_dz_mm = (
                None if marker_roi_approx is None or taught_target is None else
                round(1000.0 * (marker_roi_approx["z_m"] - float(taught_target["z_m"])), 2)
            )
            # Only validated *fresh* PnP reaches the motor proposal and PASS.
            # The last valid X/Z/yaw may remain on screen when ROI is detected
            # but PnP reprojection fails. HELD data is diagnostics-only.
            if marker_display_hold is not None:
                marker_display_measurement, marker_display_held, marker_display_age_ms = (
                    marker_display_hold.observe(mono_now, marker_tracking_measurement)
                )
            else:
                marker_display_measurement = marker_tracking_measurement
                marker_display_held = False
                marker_display_age_ms = 0.0 if marker_tracking_measurement is not None else None
            target_gate = evaluate_marker_target(
                taught_target,
                x_m=None if marker_tracking_measurement is None else marker_tracking_measurement["x_m"],
                z_m=None if marker_tracking_measurement is None else marker_tracking_measurement["z_m"],
                yaw_deg=None if marker_tracking_measurement is None else marker_tracking_measurement["yaw_deg"],
                tag_valid=bool(detection is not None and marker_tracking_measurement is not None),
                source="ARUCO_PNP" if marker_tracking_measurement is not None else "-",
                angle_reliable=bool(marker_measurement is not None),
            )
            # Separate visual comparison from PASS. Recompute deltas using
            # last good sample, but never allow a held sample to PASS.
            marker_display_gate = (evaluate_marker_target(
                taught_target,
                x_m=None if marker_display_measurement is None else marker_display_measurement["x_m"],
                z_m=None if marker_display_measurement is None else marker_display_measurement["z_m"],
                yaw_deg=None if marker_display_measurement is None else marker_display_measurement["yaw_deg"],
                tag_valid=bool(marker_display_measurement is not None),
                source="ARUCO_PNP" if marker_display_measurement is not None else "-",
                angle_reliable=bool(marker_display_measurement is not None
                                    and marker_display_measurement.get("angle_reliable", False)),
            ) if marker_display_held else target_gate)
            if marker_display_held and marker_display_gate.get("enabled"):
                marker_display_gate = dict(marker_display_gate, ok=False,
                                           reason="HELD_LAST_VALID_PNP_DISPLAY_ONLY")
            if postdock_monitor:
                phase = "CAMERA_DOCKED_MONITOR"
                note = "카메라 도킹 완료 · 실시간 영상 관찰 중 (주행 명령 없음)"
            elif precision_stop_started is not None:
                phase = "CAMERA_FINAL_POSE_VERIFY"
                note = "목표 깊이 도달 · 정지 피드백 및 여러 카메라 프레임으로 최종 자세 확인 중"
            elif (live and dock_mode == "marker" and bool(target_gate.get("ok"))
                  and not bool(getattr(vehicle, "_emergency", False))
                  and not bool(getattr(vehicle, "_blocked", False))):
                phase = "CAMERA_DOCKED_PASS_STOPPING"
                note = "카메라 도킹 완료 · 마커 PASS · 정지 확인 중"
            marker_capture = None
            # The camera action is a producer, the WebUI is a *reader*.
            # Teach only from PREVIEW; a LIVE action must not update its own goal.
            if not live and marker_measurement is not None:
                wall = display_metrics.get("lidar_wall_distance_m")
                wall_value = float(wall) if wall is not None and math.isfinite(float(wall)) else float("nan")
                if raw_detection is not None:
                    marker_corner_history.append((
                        mono_now, np.asarray(raw_detection.corners_px, dtype=float).reshape(4,2).tolist()))
                marker_capture_history.append((
                    mono_now, marker_measurement["x_m"], marker_measurement["y_m"],
                    marker_measurement["z_m"], marker_measurement["yaw_deg"], wall_value,
                ))
            while marker_capture_history and mono_now - marker_capture_history[0][0] > 3.0:
                marker_capture_history.popleft()
            while marker_corner_history and mono_now - marker_corner_history[0][0] > 3.0:
                marker_corner_history.popleft()
            if not live and len(marker_capture_history) >= 15:
                captures = np.asarray(list(marker_capture_history), dtype=float)
                yaw_center = float(captures[-1, 4])
                yaws = yaw_center + np.asarray([
                    marker_wrap_deg(v - yaw_center) for v in captures[:, 4]
                ], dtype=float)
                spreads = np.ptp(captures[:, 1:4], axis=0)
                yaw_spread = float(np.ptp(yaws))
                walls = captures[:, 5][np.isfinite(captures[:, 5])]
                wall_spread = float(np.ptp(walls)) if len(walls) >= 10 else float("nan")
                stable = bool(
                    (captures[-1, 0] - captures[0, 0]) >= 0.7
                    and spreads[0] <= 0.002 and spreads[2] <= 0.002
                    and yaw_spread <= 0.50
                )
                corner_arr = np.asarray([p for ts,p in marker_corner_history],dtype=float)
                marker_capture = {
                    "stable": stable, "samples": len(captures),
                    "x_m": float(np.median(captures[:, 1])),
                    "y_m": float(np.median(captures[:, 2])),
                    "z_m": float(np.median(captures[:, 3])),
                    "yaw_deg": marker_wrap_deg(float(np.median(yaws))),
                    "base_wall_distance_m": None if len(walls) < 10 else float(np.median(walls)),
                    "spread_x_mm": float(spreads[0] * 1000.0),
                    "spread_z_mm": float(spreads[2] * 1000.0),
                    "spread_yaw_deg": yaw_spread,
                    "spread_wall_mm": None if not math.isfinite(wall_spread) else wall_spread * 1000.0,
                    "source": "ARUCO_PNP",
                }
                if border_pose_enabled:
                    marker_capture["camera_pose_model"] = MARKER_BORDER_POSE_MODEL
                if len(corner_arr) >= 15:
                    marker_capture["corners_px"] = np.median(corner_arr,axis=0).tolist()
                    marker_capture["frame_width_px"] = int(frame.shape[1])
                    marker_capture["frame_height_px"] = int(frame.shape[0])
            status_fields = {
                "two_stage_phase": (2 if mode5_final else 1) if marker_target_mode in ("marker_two_stage", "marker_two_stage_final") else None,
                "two_stage_speed_cap_mm_s": None if mode5_speed_cap is None else mode5_speed_cap * 1000.,
                "two_stage_feedback_ready": mode5_feedback_ready if mode5_final else None,
                "reapproach_phase": ("APPROACH_TO_TRIGGER" if mode6_probe else "FINAL_DOCKING") if marker_target_mode == "marker_reapproach" else None,
                "reapproach_trigger_dz_mm": reapproach_plan.get("trigger_dz_mm") if reapproach_plan else None,
                "reapproach_trigger_latched": mode6_trigger_latched,
                "marker_target_mode": marker_target_mode,
                "preview_selection_revision": preview_choice.revision if preview_choice is not None else None,
                "marker_target_enabled": bool(taught_target is not None),
                "marker_target_saved": None if taught_target is None else {
                    k: taught_target[k] for k in ("x_m", "y_m", "z_m", "yaw_deg")},
                "marker_filter_state": marker_control_filter.reason if dock_mode == "marker" else "N/A",
                "marker_approach_stage": (marker_control_measurement or {}).get("control_stage", "ACQUIRING") if dock_mode == "marker" else "N/A",
                "marker_steer_yaw_usable": bool((marker_control_measurement or {}).get("yaw_usable", False)) if dock_mode == "marker" else None,
                "marker_yaw_provisional": bool((marker_control_measurement or {}).get("yaw_provisional", False)) if dock_mode == "marker" else None,
                "marker_steer_direction_check": marker_steer_trend.state if dock_mode == "marker" else "N/A",
                "marker_yaw_hysteresis_active": marker_yaw_latch.active if dock_mode == "marker" else None,
                "marker_near_steering_priority": marker_yaw_latch.priority if dock_mode == "marker" else None,
                "marker_near_conflict_guard": marker_conflict_guard.state if dock_mode == "marker" else "N/A",
                "marker_near_speed_latched": bool(marker_near_speed_guard is not None and marker_near_speed_guard.active),
                "marker_near_speed_cap_mm_s": (marker_near_speed_guard.cap_mps * 1000.0
                    if marker_near_speed_guard is not None and marker_near_speed_guard.active else None),
                "marker_near_speed_guard_version": "MODE3_NEAR_SPEED_V18" if marker_near_speed_guard is not None else None,
                "marker_steer_x_trend_mm": marker_steer_trend.delta_x_mm if dock_mode == "marker" else None,
                "marker_steer_x_component_rps": marker_last_proposal.x_component_rps if marker_last_proposal is not None else None,
                "marker_steer_yaw_component_rps": marker_last_proposal.yaw_component_rps if marker_last_proposal is not None else None,
                "marker_steer_sign_verified_on_robot": False,
                "marker_proposed_v_mps": None if marker_last_proposal is None else round(float(marker_last_proposal.v_mps), 6),
                "marker_proposed_w_rps": None if marker_last_proposal is None else round(float(marker_last_proposal.w_rps), 6),
                "marker_proposal_reason": "WAIT_PNP" if marker_last_proposal is None else marker_last_proposal.reason,
                "marker_depth_guard": "DISABLED_IN_MARKER" if dock_mode == "marker" else "ACTIVE_IN_CLASSIC",
                "marker_max_turn_deg_s": 1.0 if dock_mode == "marker" else None,
                "marker_safety_gate_reason": (
                    "BLOCKED" if bool(getattr(vehicle, "_blocked", False)) else
                    "MOTOR_DISABLED" if not _motor_status_snapshot(vehicle)[0] and _motor_status_snapshot(vehicle)[1] != "electric" else
                    "EMERGENCY" if bool(getattr(vehicle, "_emergency", False)) else
                    "DEPTH_ROI_STOP" if dock_mode != "marker" and math.isfinite(marker_guard_clearance_m) and marker_guard_clearance_m < safety.obstacle_stop_m else
                    "PNP_OR_FOV_OR_POSE_GATE" if (marker_last_proposal is None or marker_last_proposal.v_mps <= 0.0) else
                    "OTHER_CONTROLLER_FILTER" if target_cmd.v <= 0.0 else
                    "COMMAND_PRESENT"
                ) if dock_mode == "marker" else "N/A",
                "marker_steer_x_sign": marker_x_sign if dock_mode == "marker" else None,
                "marker_steer_yaw_sign": marker_yaw_sign if dock_mode == "marker" else None,
                "marker_filter_spread_x_mm": marker_control_filter.spread_x_mm if dock_mode == "marker" else None,
                "marker_filter_spread_z_mm": marker_control_filter.spread_z_mm if dock_mode == "marker" else None,
                "marker_filter_spread_yaw_deg": marker_control_filter.spread_yaw_deg if dock_mode == "marker" else None,
                "marker_target_gate": target_gate,  # LIVE PnP PASS gate only
                "marker_display_gate": marker_display_gate,  # may hold stale deltas, NEVER PASS
                "marker_roi_estimate_valid": bool(marker_roi_approx is not None),
                "marker_roi_approx_x_m": None if marker_roi_approx is None else round(marker_roi_approx["x_m"], 5),
                "marker_roi_approx_z_m": None if marker_roi_approx is None else round(marker_roi_approx["z_m"], 5),
                "marker_roi_approx_dx_mm": marker_roi_dx_mm,
                "marker_roi_approx_dz_mm": marker_roi_dz_mm,
                "marker_display_held": bool(marker_display_held),
                "marker_display_age_ms": (None if marker_display_age_ms is None
                                          else round(float(marker_display_age_ms), 1)),
                "marker_dx_mm": marker_display_gate.get("dx_mm"),
                "marker_dz_mm": marker_display_gate.get("dz_mm"),
                "marker_dyaw_deg": marker_display_gate.get("dyaw_deg"),
                "marker_target_ok": target_gate.get("ok"),
                "marker_target_reason": target_gate.get("reason"),
                "marker_x_tolerance_mm": target_gate.get("x_tolerance_mm"),
                "marker_z_tolerance_mm": target_gate.get("z_tolerance_mm"),
                "marker_yaw_tolerance_deg": target_gate.get("yaw_tolerance_deg"),
                "marker_target_x_m": None if taught_target is None else taught_target.get("x_m"),
                "marker_target_z_m": None if taught_target is None else taught_target.get("z_m"),
                "marker_target_yaw_deg": None if taught_target is None else taught_target.get("yaw_deg"),
                "marker_target_capture": marker_capture,
                "marker_corner_source": getattr(raw_detection, "corner_source", None),
                "marker_pose_model": MARKER_BORDER_POSE_MODEL if border_pose_enabled else "SUBPIX",
                "marker_target_frame_valid": bool(marker_measurement is not None),
                "marker_tracking_frame_valid": bool(marker_tracking_measurement is not None),
                "marker_tracking_quality": (
                    "LAST_VALID_PNP_HELD" if marker_display_held else
                    "STRICT_PNP" if marker_measurement is not None else
                    "COARSE_XZ_PROVISIONAL_YAW" if marker_tracking_measurement is not None else
                    "NO_VALID_PNP"
                ),
                "marker_pnp_rejection_reason": (
                    "NO_ARUCO_ROI" if raw_detection is None else
                    "REPROJECTION_TOO_HIGH" if reprojection_rejected else
                    "POSE_INVALID_OR_OUT_OF_RANGE" if marker_tracking_measurement is None else
                    "PNP_STABILIZER_" + marker_control_filter.reason if marker_control_measurement is None else
                    "NONE"
                ),
                "marker_target_source": "ARUCO_PNP",
                "marker_cam_x_m": None if marker_display_measurement is None else round(marker_display_measurement["x_m"], 6),
                "marker_cam_y_m": None if marker_display_measurement is None else round(marker_display_measurement["y_m"], 6),
                "marker_cam_z_m": None if marker_display_measurement is None else round(marker_display_measurement["z_m"], 6),
                "marker_axis_yaw_deg": None if marker_display_measurement is None else round(marker_display_measurement["yaw_deg"], 4),
                "robot_model_name": str(robot_model_cfg.get("name", "") or ""),
                "chassis_head_m": round(float(chassis_head_m), 6),
                "chassis_tail_m": round(float(chassis_tail_m), 6),
                "chassis_width_m": round(float(chassis_width_m), 6),
                "rotation_center_x_m": round(float(robot_model_cfg.get("rotation_center_x_m", 0.0)), 6),
                "rotation_center_y_m": round(float(robot_model_cfg.get("rotation_center_y_m", 0.0)), 6),
                "manual_stage": manual_stage or "",
                "world_axis_locked": bool(world_axis_locked),
                "world_axis_lock_source": world_axis_lock_source,
                "world_axis_lock_samples": int(world_axis_lock_sample_count if world_axis_locked else len(world_axis_lock_candidates)),
                "world_axis_lock_required_samples": int(world_axis_lock_required_samples),
                "world_axis_lock_loaded": bool(world_axis_lock_loaded),
                "world_axis_lock_age_s": (
                    None if world_axis_lock_saved_at is None
                    else round(max(0.0, time.time() - world_axis_lock_saved_at), 3)
                ),
                "world_axis_corrections_frozen": bool(tag_localization_fusion.corrections_frozen),
                "manual_stage_waiting_for_pose": bool(stage_waiting_for_pose and not stage_pose_acquired_once),
                "manual_stage_pose_acquired_once": bool(stage_pose_acquired_once),
                "manual_stage_pose_wait_elapsed_s": (
                    round(max(0.0, time.monotonic() - stage_pose_wait_started_mono), 3)
                    if manual_stage and not stage_pose_acquired_once else 0.0
                ),
                "manual_stage_pose_acquire_timeout_s": stage_initial_pose_timeout_s if manual_stage else None,
                "manual_stage_pose_reacquiring": bool(stage_pose_reacquiring) if manual_stage else False,
                "manual_stage_visual_gap_s": (
                    None if not manual_stage or last_visual_valid_mono is None
                    else round(max(0.0, time.monotonic() - last_visual_valid_mono), 3)
                ),
                "manual_stage_visual_command_hold_s": stage_visual_command_hold_s if manual_stage else None,
                "manual_stage_visual_reacquire_timeout_s": stage_visual_reacquire_timeout_s if manual_stage else None,
                "tag_visible": raw_detection is not None,
                "tag_control_valid": detection is not None,
                "tag_display_held": bool(display_held),
                "tag_display_age_ms": None if display_age_ms is None else round(float(display_age_ms), 1),
                "axis_pose_locked": fused is not None,
                # Human-facing geometry uses the exact same raw filtered tracker
                # measurements as the camera HUD.  Motion-valid/fused values are
                # retained below under control_* fields.
                "axis_distance_m": None if display_metrics.get("axis_distance_m") is None else round(float(display_metrics["axis_distance_m"]), 6),
                "axis_error_m": None if display_metrics.get("axis_error_m") is None else round(float(display_metrics["axis_error_m"]), 6),
                "yaw_error_deg": None if display_metrics.get("yaw_error_deg") is None else round(float(display_metrics["yaw_error_deg"]), 4),
                "yaw_error_raw_deg": None if display_metrics.get("yaw_error_raw_deg") is None else round(float(display_metrics["yaw_error_raw_deg"]), 4),
                "axis_distance_raw_m": None if display_metrics.get("axis_distance_raw_m") is None else round(float(display_metrics["axis_distance_raw_m"]), 6),
                "axis_error_raw_m": None if display_metrics.get("axis_error_raw_m") is None else round(float(display_metrics["axis_error_raw_m"]), 6),
                "display_pose_filtered": True,
                "pose_measurement_source": str(display_metrics.get("pose_measurement_source", "-") or "-"),
                "display_pose_source": str(display_metrics.get("display_pose_source", display_metrics.get("pose_measurement_source", "-")) or "-"),
                "pose_measurement_confidence": None if display_metrics.get("pose_measurement_confidence") is None else round(float(display_metrics["pose_measurement_confidence"]), 3),
                "wall_plane_rms_mm": None if display_metrics.get("wall_plane_rms_mm") is None else round(float(display_metrics["wall_plane_rms_mm"]), 3),
                "wall_plane_inlier_ratio": None if display_metrics.get("wall_plane_inlier_ratio") is None else round(float(display_metrics["wall_plane_inlier_ratio"]), 3),
                "wall_plane_inliers": display_metrics.get("wall_plane_inliers"),
                "wall_plane_span_m": None if display_metrics.get("wall_plane_span_m") is None else round(float(display_metrics["wall_plane_span_m"]), 4),
                "pose_position_sigma_m": None if display_metrics.get("pose_position_sigma_m") is None else round(float(display_metrics["pose_position_sigma_m"]), 6),
                "pose_yaw_sigma_deg": None if display_metrics.get("pose_yaw_sigma_deg") is None else round(float(display_metrics["pose_yaw_sigma_deg"]), 3),
                "pnp_axis_distance_m": None if display_metrics.get("pnp_axis_distance_m") is None else round(float(display_metrics["pnp_axis_distance_m"]), 6),
                "pnp_axis_error_m": None if display_metrics.get("pnp_axis_error_m") is None else round(float(display_metrics["pnp_axis_error_m"]), 6),
                "pnp_yaw_error_deg": None if display_metrics.get("pnp_yaw_error_deg") is None else round(float(display_metrics["pnp_yaw_error_deg"]), 4),
                "pnp_t_camera_marker": None if detection is None else np.asarray(detection.t_camera_marker, dtype=float).round(8).tolist(),
                "rgbd_axis_distance_m": None if display_metrics.get("rgbd_axis_distance_m") is None else round(float(display_metrics["rgbd_axis_distance_m"]), 6),
                "rgbd_axis_error_m": None if display_metrics.get("rgbd_axis_error_m") is None else round(float(display_metrics["rgbd_axis_error_m"]), 6),
                "rgbd_yaw_error_deg": None if display_metrics.get("rgbd_yaw_error_deg") is None else round(float(display_metrics["rgbd_yaw_error_deg"]), 4),
                "lidar_wall_distance_m": None if display_metrics.get("lidar_wall_distance_m") is None else round(float(display_metrics["lidar_wall_distance_m"]), 6),
                "lidar_wall_rms_mm": None if display_metrics.get("lidar_wall_rms_mm") is None else round(float(display_metrics["lidar_wall_rms_mm"]), 3),
                "lidar_wall_inlier_ratio": None if display_metrics.get("lidar_wall_inlier_ratio") is None else round(float(display_metrics["lidar_wall_inlier_ratio"]), 3),
                "lidar_wall_inliers": display_metrics.get("lidar_wall_inliers"),
                "lidar_wall_span_m": None if display_metrics.get("lidar_wall_span_m") is None else round(float(display_metrics["lidar_wall_span_m"]), 4),
                "lidar_tag_ray_range_m": None if display_metrics.get("lidar_tag_ray_range_m") is None else round(float(display_metrics["lidar_tag_ray_range_m"]), 6),
                "laser_enabled": bool(lidar_enabled),
                "laser_fresh": bool(laser_age_s is not None and laser_age_s <= lidar_max_age_s and latest_laser_points),
                "laser_age_ms": None if laser_age_s is None else round(1000.0 * float(laser_age_s), 1),
                "laser_point_count": int(len(latest_laser_points)),
                "lidar_front_left_clearance_m": None if not math.isfinite(lidar_chassis.front_left_m) else round(float(lidar_chassis.front_left_m), 6),
                "lidar_front_right_clearance_m": None if not math.isfinite(lidar_chassis.front_right_m) else round(float(lidar_chassis.front_right_m), 6),
                "lidar_rear_left_clearance_m": None if not math.isfinite(lidar_chassis.rear_left_m) else round(float(lidar_chassis.rear_left_m), 6),
                "lidar_rear_right_clearance_m": None if not math.isfinite(lidar_chassis.rear_right_m) else round(float(lidar_chassis.rear_right_m), 6),
                "lidar_forward_clearance_m": None if not math.isfinite(lidar_chassis.forward_m) else round(float(lidar_chassis.forward_m), 6),
                "blocked_obstacle_zone": str(block_marker_zone or ""),
                "blocked_obstacle_x_m": None if block_marker_x_m is None else round(float(block_marker_x_m), 6),
                "blocked_obstacle_y_m": None if block_marker_y_m is None else round(float(block_marker_y_m), 6),
                "narrow_escape_active": bool(narrow_escape_active),
                "narrow_escape_zone": str(narrow_escape_zone or ""),
                "narrow_escape_elapsed_s": round(float(narrow_escape_elapsed_s), 3),
                "narrow_escape_distance_m": round(float(narrow_escape_distance_m), 6),
                "narrow_escape_clearance_gain_m": round(float(narrow_escape_clearance_gain_m), 6),
                "narrow_escape_attempt_count": int(narrow_escape_attempt_count),
                "narrow_escape_total_distance_m": round(float(narrow_escape_total_distance_m), 6),
                "laser_poll_count": int(laser_poll_count),
                "laser_latency_ms": None if laser_latency_ms is None else round(float(laser_latency_ms), 1),
                "laser_source": laser_source,
                "laser_schema": laser_schema,
                "laser_attempts": list(laser_attempts),
                "laser_diagnostics": list(laser_diagnostics),
                "laser_step_param": laser_step_param,
                "laser_last_error": laser_last_error,
                "imu_enabled": bool(imu_enabled),
                "imu_fresh": bool(imu_fresh),
                "imu_age_ms": None if imu_age_s is None else round(1000.0 * float(imu_age_s), 1),
                "imu_poll_count": int(imu_poll_count),
                "imu_latency_ms": None if imu_latency_ms is None else round(float(imu_latency_ms), 1),
                "imu_source": imu_source,
                "imu_schema": imu_schema,
                "imu_last_error": imu_last_error,
                "imu_yaw_deg": None if latest_imu_attitude is None else round(math.degrees(float(latest_imu_attitude.yaw_rad)), 4),
                "imu_roll_deg": None if latest_imu_attitude is None or latest_imu_attitude.roll_rad is None else round(math.degrees(float(latest_imu_attitude.roll_rad)), 4),
                "imu_pitch_deg": None if latest_imu_attitude is None or latest_imu_attitude.pitch_rad is None else round(math.degrees(float(latest_imu_attitude.pitch_rad)), 4),
                "imu_yaw_rate_rps": round(float(imu_yaw_rate_rps), 6),
                "imu_yaw_fusion_source": imu_yaw_fusion_source,
                "imu_map_innovation_deg": None if imu_yaw_diag is None or imu_yaw_diag.map_innovation_rad is None else round(math.degrees(float(imu_yaw_diag.map_innovation_rad)), 4),
                "fusion_map_yaw_deg": None if fusion_map_pose is None else round(math.degrees(float(fusion_map_pose[2])), 4),
                "seer_map_x_m": None if seer_map_pose is None else round(float(seer_map_pose[0]), 6),
                "seer_map_y_m": None if seer_map_pose is None else round(float(seer_map_pose[1]), 6),
                "seer_map_yaw_deg": None if seer_map_pose is None else round(math.degrees(float(seer_map_pose[2])), 4),
                "seer_localization_score": None if seer_localization_score is None else round(float(seer_localization_score), 3),
                "seer_localization_ok": bool(localization_ok),
                "straight_target_heading_deg": None if stage_straight_anchor is None else round(math.degrees(float(stage_straight_anchor[2])), 4),
                "straight_current_heading_deg": None if stage_straight_current_heading_rad is None else round(math.degrees(float(stage_straight_current_heading_rad)), 4),
                "straight_heading_error_deg": None if stage_straight_heading_error_rad is None else round(math.degrees(float(stage_straight_heading_error_rad)), 4),
                "straight_cross_track_m": None if stage_straight_cross_track_m is None else round(float(stage_straight_cross_track_m), 6),
                "straight_heading_source": "SEER map + relative IMU yaw" if manual_stage == "straight" else "-",
                "straight_camera_steering": False if manual_stage == "straight" else None,
                "fusion_innovation_position_m": None if display_metrics.get("fusion_innovation_position_m") is None else round(float(display_metrics["fusion_innovation_position_m"]), 6),
                "fusion_innovation_yaw_deg": None if display_metrics.get("fusion_innovation_yaw_deg") is None else round(float(display_metrics["fusion_innovation_yaw_deg"]), 4),
                "fusion_correction_accepted": bool(display_metrics.get("fusion_correction_accepted", False)),
                "du_error_px": None if display_metrics.get("du_error_px") is None else round(float(display_metrics["du_error_px"]), 3),
                "camera_du_px": None if display_metrics.get("display_du_px") is None else round(float(display_metrics["display_du_px"]), 3),
                "camera_du_mm": (
                    None
                    if display_metrics.get("display_du_px") is None
                    or display_metrics.get("tag_depth_m") is None
                    or abs(float(source.camera_matrix[0, 0])) <= 1e-6
                    else round(
                        1000.0
                        * float(display_metrics["tag_depth_m"])
                        * float(display_metrics["display_du_px"])
                        / float(source.camera_matrix[0, 0]),
                        3,
                    )
                ),
                "camera_angle_error_deg": None if display_metrics.get("marker_pitch_error_deg") is None else round(float(display_metrics["marker_pitch_error_deg"]), 4),
                "rotation_center_du_px": (
                    None
                    if display_metrics.get("axis_distance_m") is None
                    or display_metrics.get("axis_error_m") is None
                    or abs(float(display_metrics.get("axis_distance_m") or 0.0)) <= 1e-6
                    else round(
                        float(source.camera_matrix[0, 0])
                        * float(display_metrics["axis_error_m"])
                        / float(display_metrics["axis_distance_m"]),
                        3,
                    )
                ),
                "rotation_center_du_mm": (
                    None
                    if display_metrics.get("axis_error_m") is None
                    else round(1000.0 * float(display_metrics["axis_error_m"]), 3)
                ),
                "rotation_center_angle_error_deg": None if display_metrics.get("yaw_error_deg") is None else round(float(display_metrics["yaw_error_deg"]), 4),
                "fov_current_margin_px": (
                    None
                    if detection is None or not math.isfinite(current_fov_margin)
                    else round(float(current_fov_margin), 3)
                ),
                "fov_predicted_margin_px": (
                    None
                    if fov_predicted_margin_px is None or not math.isfinite(fov_predicted_margin_px)
                    else round(float(fov_predicted_margin_px), 3)
                ),
                "fov_guard_reason": fov_guard_reason,
                "camera_marker_x_error_m": None if visual is None else round(float(visual.camera_marker_x_m), 6),
                "camera_marker_x_filtered_m": (
                    None if getattr(controller, "straight_camera_x_filtered_m", None) is None
                    else round(float(controller.straight_camera_x_filtered_m), 6)
                ),
                "predicted_final_x_m": (
                    None if getattr(controller, "predicted_final_x_m", None) is None
                    else round(float(controller.predicted_final_x_m), 6)
                ),
                "predictive_lock_ready": bool(getattr(controller, "predictive_lock_ready", False)),
                "docking_path_locked": bool(getattr(controller, "docking_path_locked", False)),
                "docking_path_status": str(getattr(controller, "docking_path_status", "")),
                "docking_path_cross_track_m": (
                    None if getattr(controller, "docking_path_cross_track_m", None) is None
                    else round(float(controller.docking_path_cross_track_m), 6)
                ),
                "docking_path_heading_error_deg": (
                    None if getattr(controller, "docking_path_heading_error_rad", None) is None
                    else round(math.degrees(float(controller.docking_path_heading_error_rad)), 4)
                ),
                "docking_path_lookahead_m": (
                    None if getattr(controller, "docking_path_lookahead_m", None) is None
                    else round(float(controller.docking_path_lookahead_m), 4)
                ),
                "docking_path_progress_m": round(float(getattr(controller, "docking_path_progress_m", 0.0)), 6),
                "docking_path_reacquire_count": int(getattr(controller, "docking_path_reacquire_count", 0)),
                "docking_path_validation_passed": bool(getattr(controller, "docking_path_validation_passed", False)),
                "marker_pitch_error_deg": None if display_metrics.get("marker_pitch_error_deg") is None else round(float(display_metrics["marker_pitch_error_deg"]), 4),
                "tag_depth_m": None if display_metrics.get("tag_depth_m") is None else round(float(display_metrics["tag_depth_m"]), 6),
                "post_yaw_axis_refreshed": bool(world_axis_refresh_count > 0),
                "post_yaw_axis_refresh_count": int(world_axis_refresh_count),
                "post_yaw_axis_refresh_samples": int(len(world_axis_refresh_candidates)),
                "post_yaw_axis_position_spread_mm": (
                    None if world_axis_refresh_position_spread_m is None
                    else round(1000.0 * float(world_axis_refresh_position_spread_m), 3)
                ),
                "post_yaw_axis_yaw_spread_deg": (
                    None if world_axis_refresh_yaw_spread_rad is None
                    else round(math.degrees(float(world_axis_refresh_yaw_spread_rad)), 4)
                ),
                "post_yaw_axis_position_inliers": int(world_axis_refresh_position_inliers),
                "post_yaw_axis_yaw_inliers": int(world_axis_refresh_yaw_inliers),
                "post_yaw_axis_shift_mm": (
                    None if world_axis_refresh_shift_m is None
                    else round(1000.0 * float(world_axis_refresh_shift_m), 3)
                ),
                "post_yaw_axis_yaw_shift_deg": (
                    None if world_axis_refresh_yaw_shift_rad is None
                    else round(math.degrees(float(world_axis_refresh_yaw_shift_rad)), 4)
                ),
                "post_yaw_axis_reject_reason": str(world_axis_refresh_reject_reason or ""),
                "too_close_revalidate_count": int(getattr(controller, "_too_close_revalidate_count", 0)),
                "too_close_revalidate_max_attempts": int(getattr(controller, "too_close_revalidate_max_attempts", 0)),
                "near_axis_refreshed": bool(near_axis_refresh_count > 0),
                "near_axis_refresh_count": int(near_axis_refresh_count),
                "near_axis_refresh_depth_m": None if near_axis_refresh_applied_depth_m is None else round(float(near_axis_refresh_applied_depth_m), 6),
                "near_axis_position_spread_mm": None if near_axis_position_spread_m is None else round(1000.0 * float(near_axis_position_spread_m), 3),
                "near_axis_yaw_spread_deg": None if near_axis_yaw_spread_rad is None else round(math.degrees(float(near_axis_yaw_spread_rad)), 4),
                "near_axis_position_inliers": int(near_axis_position_inliers),
                "near_axis_yaw_inliers": int(near_axis_yaw_inliers),
                "near_axis_joint_inliers": int(near_axis_joint_inliers),
                "near_axis_raw_position_spread_mm": (
                    None if near_axis_raw_position_spread_m is None
                    else round(1000.0 * float(near_axis_raw_position_spread_m), 3)
                ),
                "near_axis_raw_yaw_spread_deg": (
                    None if near_axis_raw_yaw_spread_rad is None
                    else round(math.degrees(float(near_axis_raw_yaw_spread_rad)), 4)
                ),
                "near_axis_shift_mm": None if near_axis_shift_m is None else round(1000.0 * float(near_axis_shift_m), 3),
                "near_axis_yaw_shift_deg": None if near_axis_yaw_shift_rad is None else round(math.degrees(float(near_axis_yaw_shift_rad)), 4),
                "near_axis_reject_reason": str(near_axis_reject_reason or ""),
                "continuous_axis_enabled": bool(continuous_axis_enabled),
                "continuous_axis_status": str(continuous_axis_status or "-"),
                "continuous_axis_frozen": bool(continuous_axis_frozen),
                "continuous_axis_joint_inliers": int(continuous_axis_joint_inliers),
                "continuous_axis_position_spread_mm": (
                    None if continuous_axis_position_spread_m is None
                    else round(1000.0 * float(continuous_axis_position_spread_m), 3)
                ),
                "continuous_axis_yaw_spread_deg": (
                    None if continuous_axis_yaw_spread_rad is None
                    else round(math.degrees(float(continuous_axis_yaw_spread_rad)), 4)
                ),
                "continuous_axis_candidate_delta_mm": (
                    None if continuous_axis_candidate_delta_m is None
                    else round(1000.0 * float(continuous_axis_candidate_delta_m), 3)
                ),
                "continuous_axis_candidate_yaw_delta_deg": (
                    None if continuous_axis_candidate_yaw_delta_rad is None
                    else round(math.degrees(float(continuous_axis_candidate_yaw_delta_rad)), 4)
                ),
                "continuous_axis_applied_step_mm": round(1000.0 * float(continuous_axis_applied_step_m), 3),
                "continuous_axis_applied_yaw_step_deg": round(math.degrees(float(continuous_axis_applied_yaw_step_rad)), 4),
                "continuous_axis_adjustment_count": int(continuous_axis_adjustment_count),
                "continuous_axis_confirm_pending": bool(continuous_axis_pending_anchor is not None),
                "continuous_axis_freeze_wall_distance_m": round(float(continuous_axis_freeze_wall_distance_m), 3),
                "tag_depth_source": str(display_metrics.get("tag_depth_source", "-") or "-"),
                "reprojection_error_px": None if display_metrics.get("reprojection_error_px") is None else round(float(display_metrics["reprojection_error_px"]), 3),
                "marker_pnp_pose_source": display_metrics.get("marker_pnp_pose_source", ""),
                "marker_pnp_pre_recovery_error_px": display_metrics.get("marker_pnp_pre_recovery_error_px"),
                "marker_side_px": None if display_metrics.get("marker_side_px") is None else round(float(display_metrics["marker_side_px"]), 2),
                "control_axis_distance_m": None if visual is None else round(float(visual.base_distance_m), 6),
                "control_axis_error_m": None if (fused is None and coarse_axis_state is None) else round(float((fused or coarse_axis_state).y), 6),
                "control_yaw_error_deg": None if (fused is None and coarse_axis_state is None) else round(math.degrees(float((fused or coarse_axis_state).yaw)), 4),
                "control_du_error_px": None if visual is None else round(float(visual.du_error_px), 3),
                "control_tag_depth_m": None if tag_depth_m is None else round(float(tag_depth_m), 6),
                "final_depth_target_m": round(float(getattr(controller, "final_tag_depth_m", 0.50)), 3),
                "final_geometry_base_target_m": round(float(getattr(controller, "final_geometry_base_target_m", 0.0)), 6),
                "final_base_wall_distance_m": round(float(getattr(controller, "final_base_wall_distance_m", 0.72)), 6),
                "final_axis_tolerance_m": round(float(final_latched_lateral_tolerance_m), 6),
                "final_camera_x_tolerance_m": round(float(final_camera_x_tolerance_m), 6),
                "verification_axis_error_m": None if getattr(controller, "verification_lateral_m", None) is None else round(float(controller.verification_lateral_m), 6),
                "verification_yaw_error_deg": None if getattr(controller, "verification_yaw_rad", None) is None else round(math.degrees(float(controller.verification_yaw_rad)), 4),
                "centerline_verified": bool(getattr(controller, "centerline_verified", False)),
                "centerline_hold_elapsed_s": round(float(getattr(controller, "centerline_hold_elapsed_s", 0.0)), 2),
                "centerline_hold_required_s": round(float(getattr(controller, "centerline_hold_s", 3.0)), 2),
                "yaw_verified": bool(getattr(controller, "yaw_verified", False)),
                "yaw_hold_elapsed_s": round(float(getattr(controller, "yaw_hold_elapsed_s", 0.0)), 2),
                "yaw_hold_required_s": round(float(getattr(controller, "yaw_hold_s", 3.0)), 2),
                "straight_axis_latched": bool(getattr(controller, "straight_axis_latched", False)),
                "straight_only_locked": bool(getattr(controller, "straight_only_locked", False)),
                "axis_lock_state": bool(world_axis_locked),
                "camera_yaw_align_active": bool(
                    getattr(controller, "phase", None) == DockPhase.STRAIGHT_APPROACH
                    and not bool(getattr(controller, "straight_only_locked", False))
                ),
                "entry_gate_enabled": bool(
                    getattr(controller, "straight_only_entry_gate_enabled", True)
                ),
                "entry_gate_wall_distance_m": round(
                    float(getattr(controller, "straight_only_entry_gate_wall_distance_m", 1.20)), 6
                ),
                "entry_gate_reached": bool(
                    bool(getattr(controller, "straight_only_entry_gate_enabled", True))
                    and display_metrics.get("lidar_wall_distance_m") is not None
                    and math.isfinite(float(display_metrics.get("lidar_wall_distance_m")))
                    and float(display_metrics.get("lidar_wall_distance_m"))
                    <= float(getattr(controller, "straight_only_entry_gate_wall_distance_m", 1.20))
                ),
                "straight_lock_state": bool(getattr(controller, "straight_only_locked", False)),
                "final_rc_locked": bool(getattr(controller, "final_rc_locked", False)),
                "final_yaw_zero_locked": bool(getattr(controller, "final_yaw_zero_locked", False)),
                "final_rc_recovery_active": bool(getattr(controller, "_final_rc_recovery_active", False)),
                "final_rc_recovery_target_wall_m": (
                    None
                    if getattr(controller, "_final_rc_recovery_target_wall_m", None) is None
                    else round(float(controller._final_rc_recovery_target_wall_m), 6)
                ),
                "final_alignment_mode": (
                    "STRAIGHT_ONLY_LOCKED"
                    if bool(getattr(controller, "straight_only_locked", False))
                    and getattr(controller, "phase", None) in (DockPhase.STRAIGHT_APPROACH, DockPhase.FINAL_HOLD)
                    else "STRAIGHT_ONLY_ENTRY"
                    if bool(getattr(controller, "straight_only_final_enabled", False))
                    and bool(getattr(controller, "straight_only_entry_gate_enabled", True))
                    and getattr(controller, "phase", None) == DockPhase.STRAIGHT_APPROACH
                    else "AXIS_YAW_STRAIGHT"
                    if bool(getattr(controller, "axis_yaw_straight_final_enabled", False))
                    and getattr(controller, "phase", None) == DockPhase.FINAL_STRAIGHT_APPROACH
                    else "PREDICTIVE_FINAL_X"
                    if bool(getattr(controller, "forward_coupled_alignment_enabled", False))
                    and bool(getattr(controller, "predictive_final_x_enabled", False))
                    and getattr(controller, "phase", None) == DockPhase.STRAIGHT_APPROACH
                    else "FORWARD_COUPLED"
                    if bool(getattr(controller, "forward_coupled_alignment_enabled", False))
                    and getattr(controller, "phase", None) == DockPhase.STRAIGHT_APPROACH
                    else "RECOVERY_REVERSE"
                    if getattr(controller, "_final_rc_recovery_active", False)
                    and getattr(controller, "phase", None) == DockPhase.RECOVERY_REVERSE
                    else "RECOVERY_ALIGN"
                    if getattr(controller, "_final_rc_recovery_active", False)
                    else "AXIS_SYNC"
                    if (
                        bool(getattr(controller, "final_rc_locked", False))
                        and bool(getattr(controller, "final_yaw_zero_locked", False))
                        and near_axis_refresh_enabled
                        and near_axis_refresh_count < near_axis_refresh_max_count
                    )
                    else "YAW_ZERO"
                    if (
                        bool(getattr(controller, "final_rc_locked", False))
                        and not bool(getattr(controller, "final_yaw_zero_locked", False))
                    )
                    else "DUAL_0P1MM"
                    if (
                        bool(getattr(controller, "final_rc_locked", False))
                        and bool(getattr(controller, "final_yaw_zero_locked", False))
                    )
                    else "RC_CAPTURE"
                    if getattr(controller, "_precision_axis_refreshed", False)
                    else "PRECISE_AXIS_WAIT"
                ),
                "final_hold_elapsed_s": round(0.0 if success_hold_since is None else max(0.0, time.monotonic() - success_hold_since), 2),
                "final_hold_required_s": round(float(final_success_hold_s), 2),
                "clearance_m": None if not math.isfinite(clearance_m) else round(float(clearance_m), 6),
                "target_v_mps": round(float(target_cmd.v), 6),
                "target_w_rps": round(float(target_cmd.omega), 6),
                "sent_v_mps": round(float(sent_cmd.v), 6),
                "sent_w_rps": round(float(sent_cmd.omega), 6),
                "motion_transmitted": bool(live),
                "seer_vx_mps": round(float(getattr(vehicle, "_vx", 0.0) or 0.0), 6),
                "seer_w_rps": round(float(getattr(vehicle, "_w", 0.0) or 0.0), 6),
                "dock_mode": dock_mode,
                "blocked": bool(getattr(vehicle, "_blocked", False)),
                "block_reason": str(getattr(vehicle, "_block_reason", "") or ""),
                "blocked_event_count": int(blocked_event_count),
                "blocked_duration_ms": None if blocked_since_mono is None else round(1000.0 * max(0.0, time.monotonic() - blocked_since_mono), 1),
                "hard_stop_latched": bool(hard_stop_latched),
                "motion_command_hz": round(float(motion_command_hz), 2),
                "motion_command_duration_ms": int(motion_duration_ms),
                "last_motion_dispatch_v_mps": last_motion_dispatch_v_mps,
                "last_motion_dispatch_w_rps": last_motion_dispatch_w_rps,
                "last_motion_dispatch_age_ms": (None if last_motion_dispatch_mono is None else
                    round(1000.0 * max(0.0, time.monotonic() - last_motion_dispatch_mono), 1)),
                "motion_ack_timeout_streak": int(consecutive_motion_ack_timeouts),
                "motion_tx_deferred": bool(motion_tx_deferred),
                "motion_io_pending": bool(motion_io_task is not None and not motion_io_task.done()),
                "motion_io_age_ms": None if motion_io_started_mono is None else round(1000.0 * max(0.0, time.monotonic() - motion_io_started_mono), 1),
                "motion_io_soft_timeout_count": int(motion_io_soft_timeout_count),
                "motion_io_abort_count": int(motion_io_abort_count),
                "visual_stop_pending": bool(visual_stop_task is not None and not visual_stop_task.done()),
                "visual_stop_age_ms": None if visual_stop_started_mono is None else round(1000.0 * max(0.0, time.monotonic() - visual_stop_started_mono), 1),
                "visual_stop_last_result": visual_stop_last_result,
                "control_recovery_error_count": int(control_recovery_error_count),
                "control_recovery_last_error": control_recovery_last_error,
                "last_motion_error": last_motion_error,
                "emergency": bool(getattr(vehicle, "_emergency", False)),
                "motor_enabled": bool(getattr(vehicle, "_motor_flag", True)),
                "motor_flag_source": str(getattr(vehicle, "_motor_flag_source", "legacy") or "legacy"),
                "electric_state": getattr(vehicle, "_electric_state", None),
                "motor_left_cmd_rpm": round(float(motor_left_rpm), 2),
                "motor_right_cmd_rpm": round(float(motor_right_rpm), 2),
                "camera_loop_hz": round(float(camera_loop_hz), 2),
                "preview_fps_actual": round(float(preview_fps_actual), 2),
                "preview_seq": int(preview_seq),
                "preview_drop_count": int(preview_drop_count),
                "preview_render_ms": None if preview_last_duration_ms is None else round(float(preview_last_duration_ms), 1),
                "preview_age_ms": None if preview_last_complete_mono is None else round(1000.0 * max(0.0, time.monotonic() - preview_last_complete_mono), 1),
                "note": note,
                "control_probe_response": control_probe_response,
                "last_motion_response": last_motion_response,
                "last_motion_error": last_motion_error,
                "control_connected": control_health.get("connected"),
                "control_reconnect_count": control_health.get("reconnect_count"),
                "control_last_error": control_health.get("last_error", ""),
                "control_latency_ms": None if control_health.get("last_latency_sec") is None else round(1000.0 * float(control_health.get("last_latency_sec")), 1),
                "camera_owner_pid": os.getpid(),
                "session_id": session_id,
                "status_write_error_count": int(status_write_error_count),
                "status_last_write_error": status_last_write_error,
            }
            status_fields.update(recorder.status_fields())
            last_runtime_fields = dict(status_fields)
            recorder.log_telemetry({
                "timestamp_epoch_s": time.time(),
                "status": "running",
                "phase": phase,
                **status_fields,
            })
            if time.time() - last_status_write >= 0.10:
                publish("running", phase, note or "camera docking running", **status_fields)
            if time.time() - last_preview_write >= preview_interval_s:
                # Rendering, depth colormap, resizing, JPEG encoding and the
                # cross-process file publish all happen off the control loop.
                # There is never a queue: when the worker is still busy this
                # frame is dropped, so the browser always receives a recent
                # frame instead of accumulating seconds of latency.
                if preview_task is None:
                    preview_task = asyncio.create_task(
                        asyncio.to_thread(
                            _render_and_write_preview,
                            preview_path,
                            frame.copy(),
                            camera_frame.depth_m if depth_enabled else None,
                            source=source,
                            detector=detector,
                            detection=raw_detection,
                            t_base_camera=t_b_c,
                            t_marker_dock=t_m_d,
                            cfg=cfg,
                            depth_cfg=depth_cfg,
                            clearance_m=clearance_m,
                            control_valid=detection is not None,
                            control_note=note,
                            jpeg_quality=preview_jpeg_quality,
                            display_metrics=dict(display_metrics),
                            taught_marker_target=None if taught_target is None else dict(taught_target),
                            marker_measurement=(None if marker_display_measurement is None else
                                dict(marker_display_measurement, display_held=marker_display_held)),
                            marker_gate=dict(marker_display_gate),
                            telemetry_path=telemetry_path,
                            telemetry={
                                **status_fields,
                                "schema": 1,
                                "session_id": session_id,
                                "started_at": start_wall,
                                "status": "running",
                                "run_mode": run_mode,
                                "phase": phase,
                                "message": note or "camera docking running",
                                "action_id": action_id,
                                "robot_ip": str(getattr(vehicle, "robot_ip", "") or ""),
                                "preview_seq": int(preview_seq + 1),
                            },
                            recorder=recorder,
                        )
                    )
                else:
                    preview_drop_count += 1
                last_preview_write = time.time()

            if manual_stage and stage_complete:
                final_phase = stage_complete_phase or f"STAGE_{manual_stage.upper()}_DONE"
                final_message = stage_complete_message or f"manual stage {manual_stage} complete"
                publish(
                    "finished",
                    final_phase,
                    final_message,
                    **{**status_fields, "terminal_message": final_message},
                )
                return DockingRunResult(True, final_message, final_phase)

            if live and dock_mode == "marker":
                # Certify a fresh optical PASS while the AMR is stationary and safe.
                vehicle_safe, _ = _vehicle_safety(vehicle, stale_after_s=status_timeout_s)
                marker_stationary = (
                    abs(float(getattr(vehicle, "_vx", 0.0) or 0.0)) <= 0.001
                    and abs(float(getattr(vehicle, "_w", 0.0) or 0.0)) <= 0.005
                    and abs(float(sent_cmd.v)) < 1e-6
                    and abs(float(sent_cmd.omega)) < 1e-6
                )
                if mode6_probe and mode6_trigger_latched and vehicle_safe and marker_stationary and not hard_stop_latched:
                    from .reapproach_docking import reached, PHASE as trigger_phase
                    if detection is not None and reached(taught_target, marker_measurement, reapproach_plan["trigger_dz_mm"], tolerance_mm=float(taught_target["z_tolerance_m"])*1000.):
                        final_phase = trigger_phase
                        final_message = f"6번 복귀 기준 ΔZ {reapproach_plan['trigger_dz_mm']:g}mm 도달 · 정지 · 직전 위치 복귀 준비"
                        publish("finished", final_phase, final_message, **status_fields)
                        return DockingRunResult(True, final_message, final_phase)
                marker_pass = (not mode6_probe and bool(target_gate.get("ok")) and vehicle_safe
                               and marker_stationary and not hard_stop_latched
                               and (not mode5_final or bool(two_stage_guard())))
                speed_sample_at = getattr(vehicle, '_marker_pose_velocity_at', 0.)
                speed_feedback_fresh = 0 <= mono_now - speed_sample_at <= .5
                if verify_tight_pose:
                    pending_motion = (motion_io_task is not None and not motion_io_task.done()
                                      and (abs(motion_io_cmd.v) >= 1e-6 or abs(motion_io_cmd.omega) >= 1e-6))
                    speed_feedback_fresh = (speed_feedback_fresh and precision_stop_started is not None
                                            and speed_sample_at >= precision_stop_started and not pending_motion)
                if (vehicle_safe and marker_stationary and speed_feedback_fresh
                        and nearly_stopped(vehicle) and not hard_stop_latched):
                    if now != last_alignment_frame:
                        alignment_pose_window.add(mono_now, frame_errors(taught_target, marker_measurement))
                        last_alignment_frame = now
                else:
                    alignment_pose_window.frames.clear()
                final_pose_report = None
                final_deltas = target_gate
                if verify_tight_pose:
                    marker_pass = False
                    if precision_stop_started is not None:
                        final_pose_report = alignment_pose_window.report(
                            marker_target_mode, require_alignment=True, window_source='AFTER_ALIGNMENT_STOP'
                        )
                        marker_pass = final_pose_report['quality'] == 'STABLE'
                        final_deltas = final_pose_report
                        if (not marker_pass and (final_pose_report['quality'] == 'OUT_OF_TOLERANCE'
                                or mono_now - precision_stop_started >= FINAL_VERIFY_TIMEOUT_S)):
                            if not vehicle_safe or hard_stop_latched:
                                final_pose_report['reason'] = 'FINAL_SAFETY_STATE_UNCONFIRMED'
                            elif not speed_feedback_fresh or not marker_stationary or not nearly_stopped(vehicle):
                                final_pose_report['reason'] = 'FINAL_STOP_FEEDBACK_UNCONFIRMED'
                            recorder.final_marker_pose = final_pose_report
                            raise RuntimeError(f"정지 후 최종 자세 확인 실패 · {final_pose_report['reason']}")
                if marker_pass:
                    final_phase = "DOCKED"
                    final_message = ("marker target maintained at rest: "
                                     f"dX={final_deltas['dx_mm']:+.3f}mm, "
                                     f"dZ={final_deltas['dz_mm']:+.3f}mm, "
                                     f"dYaw={final_deltas['dyaw_deg']:+.3f}deg")
                    recorder.final_marker_pose = final_pose_report or alignment_pose_window.report(marker_target_mode)
                    publish("finished", final_phase, final_message, **status_fields)
                    return DockingRunResult(True, final_message, final_phase)
            if dock_mode != "marker" and fused is not None and visual is not None:
                final_depth_target_m = float(getattr(controller, "final_tag_depth_m", 0.50))
                final_depth_tol_m = float(getattr(controller, "final_tag_depth_tolerance_m", 0.03))
                final_wall_target_m = float(getattr(controller, "final_base_wall_distance_m", 0.72))
                final_wall_tol_m = float(getattr(controller, "final_base_wall_tolerance_m", 0.015))
                final_wall_distance_m = (
                    float(visual.wall_distance_m)
                    if visual.wall_distance_m is not None
                    else float(visual.base_distance_m)
                )
                verify_lateral = getattr(controller, "verification_lateral_m", None)
                verify_yaw = getattr(controller, "verification_yaw_rad", None)
                if verify_lateral is None:
                    verify_lateral = float(fused.y)
                if verify_yaw is None:
                    verify_yaw = float(fused.yaw)
                camera_marker_x_error_m = float(visual.camera_marker_x_m)
                camera_marker_x_gate_m = (
                    float(controller.straight_camera_x_filtered_m)
                    if getattr(controller, "straight_camera_x_filtered_m", None) is not None
                    and math.isfinite(float(controller.straight_camera_x_filtered_m))
                    else camera_marker_x_error_m
                )
                # Automatic docking is deliberately fail-closed. When the optional
                # post-yaw axis refresh is enabled, final motion is not trusted until
                # at least one stationary refresh has completed. If it is disabled by
                # profile, do not make DOCKED impossible merely because no refresh ran.
                post_yaw_axis_ready = bool(
                    (not world_axis_refresh_enabled)
                    or (world_axis_refresh_max_count >= 1 and world_axis_refresh_count >= 1)
                )
                in_final_hold = getattr(controller, "phase", None) == DockPhase.FINAL_HOLD
                if in_final_hold:
                    if final_hold_reference is None:
                        final_hold_reference = {
                            "axis_m": float(verify_lateral),
                            "camera_x_m": float(camera_marker_x_gate_m),
                            "yaw_rad": float(verify_yaw),
                            "wall_m": float(final_wall_distance_m),
                        }
                        final_stationary_history.clear()
                        success_hold_since = None
                    # Record only physical pose/wall evidence.  Raw SEER vx/w is
                    # diagnostic telemetry and is intentionally not a terminal
                    # gate because it has shown false spikes on a stationary AMR.
                    if seer_map_pose is not None and math.isfinite(final_wall_distance_m):
                        final_stationary_history.append((
                            time.monotonic(),
                            float(seer_map_pose[0]),
                            float(seer_map_pose[1]),
                            float(seer_map_pose[2]),
                            float(final_wall_distance_m),
                        ))
                    cutoff = time.monotonic() - final_stationary_window_s
                    while final_stationary_history and final_stationary_history[0][0] < cutoff:
                        final_stationary_history.popleft()

                    (
                        final_hold_stationary_confirmed,
                        final_hold_position_span_m,
                        final_hold_yaw_span_rad,
                        final_hold_wall_span_m,
                    ) = _final_stationary_window_metrics(
                        final_stationary_history,
                        min_span_s=final_stationary_min_span_s,
                        pose_span_m=final_stationary_pose_span_m,
                        yaw_span_rad=final_stationary_yaw_span_rad,
                        wall_span_m=final_stationary_wall_span_m,
                    )
                else:
                    final_hold_reference = None
                    final_stationary_history.clear()
                    final_hold_stationary_confirmed = False
                    final_hold_position_span_m = float("inf")
                    final_hold_yaw_span_rad = float("inf")
                    final_hold_wall_span_m = float("inf")

                ref = final_hold_reference or {}
                ref_axis_m = abs(float(ref.get("axis_m", float("inf"))))
                ref_camera_x_m = abs(float(ref.get("camera_x_m", float("inf"))))
                ref_yaw_rad = abs(float(ref.get("yaw_rad", float("inf"))))
                current_axis_m = abs(float(verify_lateral))
                current_camera_x_m = abs(float(camera_marker_x_gate_m))
                current_yaw_rad = abs(float(verify_yaw))
                success_now = (
                    in_final_hold
                    and bool(getattr(controller, "straight_axis_latched", False))
                    and post_yaw_axis_ready
                    and abs(final_wall_distance_m - final_wall_target_m) <= final_wall_tol_m
                    # Entry reference must have been good...
                    and ref_axis_m <= final_latched_lateral_tolerance_m
                    and ref_camera_x_m <= final_camera_x_tolerance_m
                    and ref_yaw_rad <= final_latched_yaw_tolerance_rad
                    # ...and the CURRENT robust geometry must still be good for
                    # the entire stationary hold.  Do not certify a pose that
                    # drifted after FINAL_HOLD entry.
                    and current_axis_m <= final_latched_lateral_tolerance_m
                    and current_camera_x_m <= final_camera_x_tolerance_m
                    and current_yaw_rad <= final_latched_yaw_tolerance_rad
                    and final_hold_stationary_confirmed
                    # Teach-and-repeat optical reference: additional requirement,
                    # never a substitute for obstacle / physical-stability gates.
                    and (taught_target is None or bool(target_gate.get("ok")))
                )
                if success_now:
                    success_hold_since = success_hold_since or time.monotonic()
                else:
                    success_hold_since = None
            else:
                success_hold_since = None
            success_hold_elapsed_s = 0.0 if success_hold_since is None else max(0.0, time.monotonic() - success_hold_since)
            if status_fields is not None:
                status_fields["final_hold_elapsed_s"] = round(success_hold_elapsed_s, 2)
                status_fields["final_hold_required_s"] = round(final_success_hold_s, 2)
                status_fields["final_stationary_confirmed"] = bool(final_hold_stationary_confirmed)
                status_fields["final_stationary_position_span_mm"] = (
                    None if not math.isfinite(final_hold_position_span_m) else round(final_hold_position_span_m * 1000.0, 2)
                )
                status_fields["final_stationary_yaw_span_deg"] = (
                    None if not math.isfinite(final_hold_yaw_span_rad) else round(math.degrees(final_hold_yaw_span_rad), 3)
                )
                status_fields["final_stationary_wall_span_mm"] = (
                    None if not math.isfinite(final_hold_wall_span_m) else round(final_hold_wall_span_m * 1000.0, 2)
                )
                status_fields["final_depth_target_m"] = round(float(getattr(controller, "final_tag_depth_m", 0.50)), 3)
                status_fields["final_base_wall_distance_m"] = round(float(getattr(controller, "final_base_wall_distance_m", 0.72)), 3)
            if success_hold_elapsed_s >= final_success_hold_s:
                controller.phase = DockPhase.DOCKED
                final_phase = "DOCKED"
                final_axis_mm = abs(float((final_hold_reference or {}).get("axis_m", 0.0))) * 1000.0
                final_camera_x_mm = abs(float((final_hold_reference or {}).get("camera_x_m", 0.0))) * 1000.0
                final_tol_mm = 1000.0 * max(
                    float(final_latched_lateral_tolerance_m),
                    float(final_camera_x_tolerance_m),
                )
                final_yaw_tol_deg = math.degrees(float(final_latched_yaw_tolerance_rad))
                final_message = (
                    f"post-yaw + early near-field marker axis refreshed; "
                    f"final axis={final_axis_mm:.3f} mm, robust camera-marker X={final_camera_x_mm:.3f} mm "
                    f"(targets <= {final_tol_mm:.3f} mm); yaw target <= {final_yaw_tol_deg:.3f} deg; "
                    f"RC-to-wall {final_wall_distance_m:.3f} m target {final_wall_target_m:.3f} m "
                    f"physically stationary for {final_success_hold_s:.1f}s"
                )
                publish("finished", final_phase, final_message, **status_fields)
                return DockingRunResult(True, final_message, final_phase)
            if live and getattr(controller, "phase", None) == DockPhase.ABORTED:
                final_phase = "ABORTED"
                final_message = "docking controller aborted"
                break

        publish(
            "finished" if final_phase == "DOCKED" else "stopped",
            final_phase,
            final_message,
            **{**last_runtime_fields, "terminal_message": final_message},
        )
        return DockingRunResult(final_phase == "DOCKED", final_message, final_phase)
    except asyncio.CancelledError:
        final_phase = "CANCELLED"
        final_message = "도킹 Action이 사용자에 의해 취소되었습니다"
        publish("cancelled", final_phase, final_message, **last_runtime_fields)
        raise
    except Exception as exc:
        if isinstance(exc, CameraOpenError):
            final_phase = "CAMERA_OPEN_FAILED"
            final_message = str(exc)
        else:
            final_phase = "FAILED"
            final_message = f"{type(exc).__name__}: {exc}"
        publish(
            "failed", final_phase, final_message,
            **{**last_runtime_fields, "terminal_message": final_message},
        )
        return DockingRunResult(False, final_message, final_phase)
    finally:
        docking_task = asyncio.current_task()

        async def finish_owned_camera():
            try:
                if mode3_producer_started:
                    from .marker_charge_observer import invalidate_mode3_dz_sample
                    invalidate_mode3_dz_sample(vehicle, action_id=action_id, producer_id=session_id,
                                               reason="CAMERA_PRODUCER_STOPPED")
                if motion_io_task is not None:
                    if not motion_io_task.done():
                        _abort_docking_control_transport(vehicle)
                        motion_io_task.cancel()
                    try:
                        await asyncio.wait_for(asyncio.shield(motion_io_task), timeout=0.6)
                    except (asyncio.CancelledError, Exception):
                        pass
                if visual_stop_task is not None:
                    if not visual_stop_task.done():
                        visual_stop_task.cancel()
                    try:
                        await asyncio.wait_for(asyncio.shield(visual_stop_task), timeout=0.6)
                    except (asyncio.CancelledError, Exception):
                        pass
                if laser_task is not None:
                    if not laser_task.done():
                        laser_task.cancel()
                    try:
                        await laser_task
                    except (asyncio.CancelledError, Exception):
                        pass
                if imu_task is not None:
                    if not imu_task.done():
                        imu_task.cancel()
                    try:
                        await imu_task
                    except (asyncio.CancelledError, Exception):
                        pass
                if preview_task is not None:
                    try:
                        await asyncio.wait_for(asyncio.shield(preview_task), timeout=1.0)
                    except Exception:
                        pass
                if smoother is not None:
                    smoother.reset()
                stop_message = ""
                if live and camera_session is not None:
                    stop_message = await _safe_stop(vehicle)
                    stop_at = time.monotonic()
                    try:
                        current = read_docking_status(status_path)
                        current = dict(current)
                        current["stop_result"] = stop_message
                        current["updated_at"] = time.time()
                        _atomic_json(status_path, current)
                    except Exception:
                        pass
                    pose_report = getattr(recorder, 'final_marker_pose', None)
                    poll_color = getattr(source, 'poll_color_frame', None)
                    capture_s = min(CAPTURE_S, start_mono + runtime_limit - stop_at - .05)
                    if (final_phase == 'DOCKED' and getattr(recorder, 'enabled', False) and pose_report
                            and pose_report['reason'] == 'TOO_FEW_FRESH_STRICT_PNP_FRAMES'
                            and callable(poll_color) and capture_s >= MIN_SPAN_S
                            and stop_message.startswith(('API 2000 open-loop stop confirmed', 'API 2010 zero fallback confirmed'))):
                        def can_measure():
                            return (not getattr(docking_task, 'cancelling', lambda: 0)()
                                    and int(getattr(vehicle, '_motor_recovery_epoch', 0)) == motor_recovery_epoch
                                    and not getattr(vehicle, '_mode3_output_stop_requested', False)
                                    and _vehicle_safety(vehicle, stale_after_s=status_timeout_s)[0])

                        def sample_pose():
                            frame = poll_color()
                            if frame is None:
                                return None
                            detection = detector.detect(frame.color_bgr)
                            measurement = measurement_from_pnp(detection, max_reprojection_error_px=strict_reprojection_limit)
                            return float(frame.timestamp_s), frame_errors(taught_target, measurement)

                        try:
                            recorder.final_marker_pose = await collect_at_alignment_stop(vehicle, marker_target_mode,
                                sample=sample_pose, can_measure=can_measure, stop_at=stop_at, duration_s=capture_s)
                        except Exception:
                            recorder.final_marker_pose = dict(pose_report, reason='CAMERA_MEASUREMENT_FAILED')
                record_status = (
                    "finished" if final_phase == "DOCKED" else
                    "cancelled" if final_phase == "CANCELLED" else
                    "failed" if final_phase in {"FAILED", "CAMERA_OPEN_FAILED"} else
                    "stopped"
                )
                try:
                    await asyncio.to_thread(
                        recorder.finish,
                        status=record_status,
                        phase=final_phase,
                        message=final_message,
                        stop_result=stop_message,
                    )
                except Exception:
                    pass
                if camera_session is not None:
                    try:
                        current = read_docking_status(status_path)
                        current = dict(current)
                        current.update(recorder.status_fields())
                        current["updated_at"] = time.time()
                        _atomic_json(status_path, current)
                    except Exception:
                        pass
            finally:
                close_error = None
                closing_source = source if source is not None else source_holder.get("source")
                if closing_source is not None:
                    try:
                        await camera_thread_call(closing_source.close)
                    except Exception as exc:
                        close_error = f"CAMERA_CLOSE_FAILED: {type(exc).__name__}: {exc}"
                if close_error is None and camera_lease is not None:
                    try:
                        camera_lease.release()
                    except Exception as exc:
                        close_error = f"CAMERA_LEASE_RELEASE_FAILED: {type(exc).__name__}: {exc}"
                if close_error is None:
                    end_camera_session(camera_session)
                else:
                    # Never advertise an available camera while native close
                    # or lease release is unconfirmed. Keep this owner reserved.
                    try:
                        publish("failed", "CAMERA_RELEASE_FAILED", close_error,
                                camera_cleanup_error=close_error)
                    except Exception:
                        pass
                    raise RuntimeError(close_error)

        await complete_camera_cleanup(finish_owned_camera())


def runtime_status_path_for(runtime_dir: Path) -> Path:
    return Path(runtime_dir) / "seer-docking-status.json"


def runtime_preview_path_for(runtime_dir: Path) -> Path:
    return Path(runtime_dir) / "seer-docking-preview.jpg"
