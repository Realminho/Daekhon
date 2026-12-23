"""Camera-based staged docking control used by simulation and the real AMR."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
import time

import numpy as np

from .controller import DockPhase
from .geometry import transform_from_xyz_rpy, validate_transform, wrap_angle
from .model import DockParams, VelocityCommand, clamp
from .vision import marker_horizontal_pitch_deg


OBSERVATION_SCHEMA = "camera_du_pitch_reliability_recovery_v3"
ACTION_SCHEMA = "signed_linear_angular_v1"


@dataclass(slots=True)
class VisualTarget:
    """Expected camera measurements when the base is centred and straight."""

    du_px: float
    pitch_rad: float
    tag_depth_m: float


@dataclass(slots=True)
class VisualDockObservation:
    """Only the visual quantities needed by the docking policy/controller."""

    base_distance_m: float
    goal_distance_m: float
    du_px: float
    target_du_px: float
    marker_pitch_rad: float
    target_pitch_rad: float
    fx_px: float
    tag_depth_m: float
    # LiDAR wall distance measured from the AMR rotation centre.  When absent,
    # the controller falls back to the fused marker-axis base distance.
    wall_distance_m: float | None = None
    v: float = 0.0
    omega: float = 0.0
    visible: bool = True
    angle_reliable: bool = True
    fov_margin_normalized: float = 0.0
    fused_lateral_m: float | None = None
    fused_yaw_rad: float | None = None
    # Coarse marker-normal geometry may be available before the pose is precise
    # enough for millimetre-class centreline control.  It is used only to aim
    # the chassis toward the centreline immediately at startup.
    coarse_lateral_m: float | None = None
    coarse_yaw_rad: float | None = None

    @property
    def remaining_m(self) -> float:
        return float(self.base_distance_m - self.goal_distance_m)

    @property
    def du_error_px(self) -> float:
        return float(self.du_px - self.target_du_px)

    @property
    def camera_marker_x_m(self) -> float:
        """Metric horizontal residual to the *expected* camera target.

        ``du_px`` is the observed marker-centre displacement from optical cx,
        while ``target_du_px`` is the displacement expected from the configured
        camera mount when the AMR rotation centre is on the dock axis and yaw is
        zero.  The final camera gate must therefore use ``du_error_px`` rather
        than raw ``du_px``.  For a centred/yaw-zero mount the target is zero, so
        this remains the familiar optical-centre error.
        """

        return float(self.tag_depth_m * self.du_error_px / max(1.0, self.fx_px))

    @property
    def bearing_error_rad(self) -> float:
        return math.atan2(self.du_error_px, max(1.0, float(self.fx_px)))

    @property
    def image_bearing_rad(self) -> float:
        """Actual tag bearing from the optical centre, used only for FOV safety."""
        return math.atan2(float(self.du_px), max(1.0, float(self.fx_px)))

    @property
    def pitch_error_rad(self) -> float:
        return wrap_angle(self.marker_pitch_rad - self.target_pitch_rad)


def visual_target_for_base_distance(
    t_base_camera: np.ndarray,
    t_marker_dock: np.ndarray,
    camera_matrix: np.ndarray,
    base_distance_m: float,
) -> VisualTarget:
    """Project the centred/yaw-zero target for the configured camera offset.

    A non-zero camera x/y/yaw offset means camera optical centre and marker
    centre generally should *not* coincide.  The target du is consequently
    recomputed for the current approach distance.
    """

    t_b_c = validate_transform(t_base_camera)
    t_m_d = validate_transform(t_marker_dock)
    k = np.asarray(camera_matrix, dtype=float)
    if k.shape != (3, 3):
        raise ValueError("camera_matrix must be 3x3")
    t_d_b = transform_from_xyz_rpy(
        [float(base_distance_m), 0.0, 0.0],
        [0.0, 0.0, math.pi],
    )
    t_m_b = t_m_d @ t_d_b
    t_c_m = np.linalg.inv(t_b_c) @ np.linalg.inv(t_m_b)
    x, _, z = [float(value) for value in t_c_m[:3, 3]]
    if z <= 1e-6:
        raise ValueError("configured centred docking pose places marker behind camera")
    du_px = float(k[0, 0]) * x / z
    return VisualTarget(
        du_px=du_px,
        pitch_rad=math.radians(marker_horizontal_pitch_deg(t_c_m)),
        tag_depth_m=z,
    )


class CameraVisualServoController:
    """Camera docking controller with a strict geometric phase sequence.

    Normal docking uses the camera-derived pose of the AMR *rotation centre*
    in the dock frame. The sequence is deliberately decoupled:

    1. move the AMR rotation centre onto the frozen initial tag centre axis,
    2. rotate only coarsely so the chassis is approximately facing the marker,
    3. keep the accepted marker axis frozen and validate a short robust ArUco
       pose window before constructing the virtual docking path,
    4. capture the AMR rotation-centre axis error to the configured precision band,
    5. rotate in place to near-zero yaw while guarding that physical centreline,
    6. follow a Cubic Hermite merge path with Pure Pursuit + heading feedback,
       then enter the protected straight-only lane when configured,
    7. use camera-X as an independent final verification signal rather than as
       a steering target, and
    8. use bounded reverse recovery only when the physical geometry is truly
       infeasible.

    This ordering deliberately avoids spending tens of seconds chasing an exact
    yaw before the fresh post-turn geometry is available.  It also keeps the
    precision yaw separate from the camera/axis convergence so the last segment
    can be nearly straight.

    ``fused_lateral_m`` / ``fused_yaw_rad`` are expected to come from the
    marker-centre NORMAL AXIS -> AMR rotation-centre geometry, temporally
    smoothed by the wheel/IMU EKF.  In the default live-style configuration
    camera DU is never used to define the physical docking centreline. Before
    a reliable marker normal is available it is retained for visibility/FOV
    protection; during the final precision leg only the offset-corrected DU
    residual receives a small secondary trim toward zero.
    """

    def __init__(
        self,
        params: DockParams | None = None,
        du_bearing_gain: float = 2.4,
        pitch_gain: float = 1.65,
        distance_gain: float = 0.65,
        du_tolerance_px: float = 10.0,
        pitch_tolerance_deg: float = 1.0,
        command_deadband_px: float = 1.0,
        command_deadband_deg: float = 0.25,
        camera_forward_m: float = 0.0,
        camera_left_m: float = 0.0,
        camera_yaw_rad: float = 0.0,
        angle_required_base_distance_m: float = 0.95,
        centerline_tolerance_m: float = 0.002,
        centerline_lock_target_m: float = 0.001,
        centerline_recenter_tolerance_m: float = 0.006,
        centerline_max_heading_deg: float = 35.0,
        centerline_min_run_m: float = 0.15,
        centerline_final_clearance_m: float = 0.18,
        centerline_turn_gain: float = 2.2,
        centerline_drive_gain: float = 0.80,
        centerline_heading_gain: float = 1.25,
        centerline_heading_limit_rps: float = 0.06,
        centerline_realign_heading_deg: float = 9.0,
        direct_centerline_enabled: bool = True,
        direct_centerline_max_lateral_m: float = 0.100,
        direct_centerline_max_yaw_deg: float = 12.0,
        direct_centerline_lookahead_m: float = 0.45,
        direct_centerline_max_linear_mps: float = 0.060,
        direct_centerline_omega_limit_rps: float = 0.035,
        direct_centerline_heading_gain: float = 1.15,
        yaw_align_gain: float = 2.4,
        yaw_align_speed_deg_s: float = 2.0,
        coarse_yaw_tolerance_deg: float = 4.0,
        coarse_yaw_hold_s: float = 0.35,
        precision_yaw_start_depth_m: float = 0.72,
        precision_yaw_speed_deg_s: float = 0.60,
        precision_yaw_tolerance_deg: float = 0.50,
        precision_yaw_hold_s: float = 0.35,
        require_near_axis_refresh_before_precision_yaw: bool = False,
        final_straight_max_linear_mps: float = 0.05,
        final_straight_range_speed_gain: float = 0.55,
        final_straight_realign_error_m: float = 0.002,
        straight_realign_yaw_deg: float = 0.75,
        straight_heading_hold_gain: float = 1.4,
        straight_heading_limit_rps: float = 0.02,
        straight_du_hold_gain: float = 1.15,
        straight_du_hold_limit_rps: float = 0.018,
        straight_du_slowdown_start_px: float = 5.0,
        recovery_enabled: bool = True,
        autonomous_reverse_recovery_enabled: bool = False,
        recovery_reverse_distance_m: float = 0.75,
        visibility_recovery_reverse_distance_m: float = 0.40,
        recovery_max_standoff_m: float = 1.90,
        recovery_reverse_speed_mps: float = 0.07,
        recovery_max_attempts: int = 3,
        recovery_fov_trigger_normalized: float = -0.70,
        centerline_fov_turn_slow_normalized: float = -0.72,
        centerline_fov_turn_stop_normalized: float = -0.92,
        centerline_fov_drive_nudge_limit_rps: float = 0.026,
        require_marker_axis_pose: bool = True,
        allow_du_steering_before_axis_lock: bool = False,
        coarse_axis_start_enabled: bool = True,
        coarse_axis_turn_gain: float = 1.8,
        coarse_axis_turn_limit_rps: float = 0.10,
        coarse_axis_heading_tolerance_deg: float = 5.0,
        visibility_acquire_turn_gain: float = 1.2,
        visibility_acquire_turn_limit_rps: float = 0.08,
        far_fov_no_reverse_distance_m: float = 1.80,
        final_tag_depth_m: float = 0.50,
        final_tag_depth_tolerance_m: float = 0.03,
        final_base_wall_distance_m: float = 0.72,
        final_base_wall_tolerance_m: float = 0.015,
        final_axis_gate_depth_m: float = 0.70,
        centerline_lock_stable_steps: int = 4,
        yaw_lock_stable_steps: int = 4,
        centerline_hold_s: float = 3.0,
        yaw_hold_s: float = 3.0,
        yaw_hold_stationary_linear_mps: float = 0.012,
        yaw_hold_stationary_angular_rps: float = 0.020,
        yaw_hold_violation_grace_s: float = 0.35,
        yaw_centerline_guard_m: float = 0.003,
        yaw_centerline_guard_steps: int = 2,
        verification_window: int = 7,
        straight_recenter_enabled: bool = True,
        straight_recenter_deadband_m: float = 0.0025,
        straight_recenter_lookahead_m: float = 0.35,
        straight_recenter_max_heading_deg: float = 4.0,
        straight_recenter_heading_gain: float = 1.0,
        straight_recenter_omega_limit_rps: float = 0.020,
        straight_recenter_yaw_deadband_deg: float = 0.15,
        straight_camera_x_filter_window: int = 9,
        straight_camera_x_filter_alpha: float = 0.20,
        straight_recenter_omega_slew_rps2: float = 0.035,
        straight_recenter_near_depth_m: float = 0.68,
        straight_recenter_near_omega_limit_rps: float = 0.008,
        require_post_yaw_axis_refresh: bool = True,
        straight_camera_x_trim_gain: float = 1.0,
        straight_axis_trim_gain: float = 0.35,
        straight_camera_x_deadband_m: float = 0.0015,
        straight_precision_slow_error_m: float = 0.012,
        straight_precision_min_speed_scale: float = 0.20,
        straight_drift_lateral_stop_m: float = 0.012,
        straight_drift_yaw_stop_deg: float = 3.0,
        straight_drift_hold_s: float = 0.60,
        near_goal_recovery_reverse_distance_m: float = 0.22,
        final_latched_lateral_tolerance_m: float = 0.002,
        final_latched_yaw_tolerance_deg: float = 0.5,
        final_camera_x_tolerance_m: float = 0.002,
        final_rc_first_enabled: bool = True,
        final_rc_lock_stable_steps: int = 3,
        final_rc_lock_release_m: float = 0.0025,
        pre_near_sync_rc_tolerance_m: float = 0.002,
        pre_near_sync_rc_release_m: float = 0.003,
        pre_near_sync_rc_lock_stable_steps: int = 4,
        final_rc_capture_max_heading_deg: float = 8.0,
        final_rc_capture_lookahead_m: float = 0.18,
        final_rc_capture_omega_limit_rps: float = 0.020,
        final_rc_capture_max_linear_mps: float = 0.040,
        final_axis_sync_after_yaw_enabled: bool = True,
        forward_coupled_alignment_enabled: bool = False,
        forward_coupled_camera_enable_rc_m: float = 0.002,
        forward_coupled_camera_full_yaw_deg: float = 0.10,
        forward_coupled_camera_zero_yaw_deg: float = 0.50,
        forward_coupled_hard_yaw_stop_deg: float = 4.0,
        forward_coupled_max_linear_mps: float = 0.012,
        predictive_final_x_enabled: bool = True,
        predictive_final_x_gain: float = 0.85,
        predictive_yaw_damping_gain: float = 0.45,
        predictive_final_x_tolerance_m: float = 0.008,
        predictive_lock_stable_steps: int = 3,
        predictive_horizon_max_m: float = 0.60,
        # ArUco virtual docking path: robustly lock a Cubic Hermite path, then
        # track it with Pure Pursuit + heading feedback.  Predictive-final-X
        # remains only for config/backward telemetry compatibility.
        hermite_path_enabled: bool = True,
        hermite_path_validation_samples: int = 7,
        hermite_path_lateral_span_m: float = 0.012,
        hermite_path_yaw_span_deg: float = 0.8,
        hermite_path_camera_span_m: float = 0.015,
        hermite_path_max_initial_yaw_deg: float = 12.0,
        hermite_path_merge_margin_m: float = 0.10,
        hermite_path_no_gate_final_straight_m: float = 0.25,
        hermite_path_validation_run_m: float = 0.25,
        hermite_path_validation_min_run_m: float = 0.10,
        hermite_path_validation_bad_steps: int = 4,
        hermite_path_max_reacquire: int = 2,
        pure_pursuit_lookahead_far_m: float = 0.40,
        pure_pursuit_lookahead_mid_m: float = 0.30,
        pure_pursuit_lookahead_near_m: float = 0.20,
        pure_pursuit_heading_gain: float = 0.65,
        pure_pursuit_omega_limit_rps: float = 0.050,
        path_lock_cross_track_m: float = 0.008,
        path_lock_heading_deg: float = 0.30,
        straight_only_final_enabled: bool = False,
        straight_only_entry_gate_enabled: bool = True,
        straight_only_entry_wall_distance_m: float = 1.20,
        straight_only_pre_entry_align_buffer_m: float = 0.20,
        straight_only_entry_stable_steps: int = 4,
        straight_only_abort_lateral_m: float = 0.015,
        straight_only_abort_camera_x_m: float = 0.012,
        straight_only_abort_yaw_deg: float = 0.6,
        straight_only_abort_steps: int = 5,
        axis_yaw_straight_final_enabled: bool = False,
        final_straight_heading_deadband_deg: float = 0.12,
        final_straight_heading_release_deg: float = 0.80,
        final_straight_heading_hold_gain: float = 0.55,
        final_straight_heading_hold_limit_rps: float = 0.0035,
        final_straight_rc_realign_m: float = 0.005,
        final_straight_rc_realign_steps: int = 5,
        final_rc_space_reserve_m: float = 0.050,
        final_rc_recovery_enabled: bool = True,
        final_rc_recovery_min_reverse_m: float = 0.18,
        final_rc_recovery_max_reverse_m: float = 0.45,
        final_rc_recovery_speed_mps: float = 0.040,
        final_rc_recovery_yaw_tolerance_deg: float = 0.35,
        final_rc_recovery_max_attempts: int = 2,
        final_rc_space_trigger_steps: int = 4,
        final_success_hold_s: float = 1.5,
        too_close_revalidate_enabled: bool = True,
        too_close_camera_margin_m: float = 0.04,
        too_close_revalidate_max_attempts: int = 1,
    ) -> None:
        self.params = params or DockParams()
        self.du_bearing_gain = float(du_bearing_gain)
        self.pitch_gain = float(pitch_gain)  # retained for config compatibility
        self.distance_gain = float(distance_gain)
        self.du_tolerance_px = max(0.1, float(du_tolerance_px))
        self.pitch_tolerance_rad = math.radians(max(0.05, float(pitch_tolerance_deg)))
        self.command_deadband_px = max(0.0, float(command_deadband_px))
        self.command_deadband_rad = math.radians(max(0.0, float(command_deadband_deg)))
        self.camera_forward_m = float(camera_forward_m)
        self.camera_left_m = float(camera_left_m)
        self.camera_yaw_rad = float(camera_yaw_rad)
        self.angle_required_base_distance_m = max(
            self.params.goal_standoff_m,
            float(angle_required_base_distance_m),
        )

        self.centerline_tolerance_m = max(
            self.params.lateral_tolerance_m,
            float(centerline_tolerance_m),
        )
        # Aim tighter than the acceptance band so camera noise and braking
        # transients do not leave the physical rotation centre sitting right
        # on the 2 mm boundary.
        # 실물 로그(2026-08-27)에서 1 mm 단일-frame lock이 센서 잡음에
        # 의해 TURN/DRIVE 전환을 반복시켰다. 허용 오차 안에서 여러 frame
        # 연속으로 안정된 경우에만 다음 단계로 넘어가도록 한다.
        # The first centreline pass is an aiming target, not the final success
        # tolerance.  Get the physical AMR rotation centre as close to the
        # frozen marker-normal axis as the sensor allows before yaw alignment.
        # With the live 2 mm generic lateral tolerance this explicitly targets
        # 1 mm instead of handing off around the wider recenter band.
        self.centerline_lock_tolerance_m = min(
            self.centerline_tolerance_m,
            max(0.0005, float(centerline_lock_target_m)),
        )
        # First yaw is intentionally coarse: only face the marker well enough
        # to rebuild geometry from a less-oblique view.  Exact yaw is deferred
        # until camera-X and the refreshed physical axis are already centered.
        self.coarse_yaw_tolerance_rad = math.radians(max(1.0, float(coarse_yaw_tolerance_deg)))
        self.yaw_lock_tolerance_rad = self.coarse_yaw_tolerance_rad
        self.coarse_yaw_hold_s = max(0.15, float(coarse_yaw_hold_s))
        # ``tag_depth_m`` is a camera/marker depth and is NOT the same quantity
        # as ``goal_standoff_m`` (rotation-centre distance in the dock frame).
        # Clamping the camera threshold against goal_standoff incorrectly pushed
        # a configured 0.72 m precision-yaw trigger above 1.0 m and caused the
        # exact-yaw phase to start much too early.  Keep this threshold in the
        # camera-depth domain; 0.55 m is only a conservative floor above the
        # nominal 0.50 m final marker depth.
        self.precision_yaw_start_depth_m = max(0.55, float(precision_yaw_start_depth_m))
        self.precision_yaw_speed_rps = min(
            self.params.max_angular_rps, math.radians(max(0.10, float(precision_yaw_speed_deg_s)))
        )
        self.precision_yaw_tolerance_rad = math.radians(max(0.02, float(precision_yaw_tolerance_deg)))
        self.precision_yaw_hold_s = max(0.15, float(precision_yaw_hold_s))
        self.require_near_axis_refresh_before_precision_yaw = bool(
            require_near_axis_refresh_before_precision_yaw
        )
        self.final_straight_max_linear_mps = max(0.005, min(
            float(final_straight_max_linear_mps), self.params.max_final_linear_mps
        ))
        self.final_straight_range_speed_gain = max(0.20, min(1.50, float(final_straight_range_speed_gain)))
        self.final_straight_realign_error_m = max(
            0.00005,
            float(final_straight_realign_error_m),
        )
        self.centerline_recenter_tolerance_m = max(
            self.centerline_tolerance_m + 0.004,
            float(centerline_recenter_tolerance_m),
        )
        self.centerline_max_heading_rad = math.radians(
            float(np.clip(centerline_max_heading_deg, 8.0, 70.0))
        )
        self.centerline_min_run_m = max(0.05, float(centerline_min_run_m))
        self.centerline_final_clearance_m = max(
            self.params.distance_tolerance_m + 0.05,
            float(centerline_final_clearance_m),
        )
        self.centerline_turn_gain = max(0.1, float(centerline_turn_gain))
        self.centerline_drive_gain = max(0.05, float(centerline_drive_gain))
        self.centerline_heading_gain = max(0.0, float(centerline_heading_gain))
        self.centerline_heading_limit_rps = max(0.0, float(centerline_heading_limit_rps))
        self.centerline_realign_heading_rad = math.radians(
            max(1.0, float(centerline_realign_heading_deg))
        )
        # Narrow-passage start: when the rotation centre is already reasonably
        # close to the frozen marker axis, behave like a car merging onto a
        # lane instead of spending room on an in-place turn.  This remains an
        # initial-axis operation: it does not bypass the settled 1 mm hand-off,
        # coarse-yaw verification or the mandatory post-yaw fresh-axis rebuild.
        self.direct_centerline_enabled = bool(direct_centerline_enabled)
        self.direct_centerline_max_lateral_m = max(0.005, float(direct_centerline_max_lateral_m))
        self.direct_centerline_max_yaw_rad = math.radians(max(1.0, float(direct_centerline_max_yaw_deg)))
        self.direct_centerline_lookahead_m = max(0.15, float(direct_centerline_lookahead_m))
        self.direct_centerline_max_linear_mps = max(
            0.005, min(float(direct_centerline_max_linear_mps), self.params.max_linear_mps)
        )
        self.direct_centerline_omega_limit_rps = max(
            0.005, min(float(direct_centerline_omega_limit_rps), self.params.max_angular_rps)
        )
        self.direct_centerline_heading_gain = max(0.1, float(direct_centerline_heading_gain))
        self.yaw_align_gain = max(0.1, float(yaw_align_gain))  # retained for config compatibility
        self.yaw_align_speed_rps = min(
            self.params.max_angular_rps,
            math.radians(max(0.1, float(yaw_align_speed_deg_s))),
        )
        self.straight_realign_yaw_rad = math.radians(
            max(math.degrees(self.params.yaw_tolerance_rad), float(straight_realign_yaw_deg))
        )
        self.straight_heading_hold_gain = max(0.0, float(straight_heading_hold_gain))
        self.straight_heading_limit_rps = max(0.0, float(straight_heading_limit_rps))
        self.straight_du_hold_gain = max(0.0, float(straight_du_hold_gain))
        self.straight_du_hold_limit_rps = max(
            0.0, min(float(straight_du_hold_limit_rps), self.params.max_angular_rps)
        )
        self.straight_du_slowdown_start_px = max(
            0.5, min(float(straight_du_slowdown_start_px), self.du_tolerance_px)
        )

        self.recovery_enabled = bool(recovery_enabled)
        self.autonomous_reverse_recovery_enabled = bool(autonomous_reverse_recovery_enabled)
        self.recovery_reverse_distance_m = max(0.15, float(recovery_reverse_distance_m))
        self.visibility_recovery_reverse_distance_m = max(
            0.20,
            float(visibility_recovery_reverse_distance_m),
        )
        self.recovery_max_standoff_m = max(
            self.params.staging_standoff_m + 0.10,
            float(recovery_max_standoff_m),
        )
        self.recovery_reverse_speed_mps = max(
            0.005,
            min(float(recovery_reverse_speed_mps), self.params.max_linear_mps),
        )
        self.recovery_max_attempts = max(0, int(recovery_max_attempts))
        self.recovery_fov_trigger_normalized = float(
            np.clip(recovery_fov_trigger_normalized, -1.0, 1.0)
        )
        # During centreline alignment, camera FOV is a constraint only.  DU is
        # not a second alignment target: if the requested turn would push the
        # tag farther toward the image edge, progressively reduce that SAME
        # turn and eventually stop rotating.  Then continue the geometric
        # centreline drive from the safest available heading.
        self.centerline_fov_turn_slow_normalized = float(
            np.clip(centerline_fov_turn_slow_normalized, -0.98, 0.50)
        )
        self.centerline_fov_turn_stop_normalized = float(
            np.clip(centerline_fov_turn_stop_normalized, -0.995, self.centerline_fov_turn_slow_normalized - 0.02)
        )
        self.centerline_fov_drive_nudge_limit_rps = max(
            0.0, min(float(centerline_fov_drive_nudge_limit_rps), self.params.max_angular_rps)
        )
        self.require_marker_axis_pose = bool(require_marker_axis_pose)
        self.allow_du_steering_before_axis_lock = bool(allow_du_steering_before_axis_lock)
        self.coarse_axis_start_enabled = bool(coarse_axis_start_enabled)
        self.coarse_axis_turn_gain = max(0.1, float(coarse_axis_turn_gain))
        self.coarse_axis_turn_limit_rps = max(0.02, min(float(coarse_axis_turn_limit_rps), self.params.max_angular_rps))
        self.coarse_axis_heading_tolerance_rad = math.radians(max(1.0, float(coarse_axis_heading_tolerance_deg)))
        self.visibility_acquire_turn_gain = max(0.1, float(visibility_acquire_turn_gain))
        self.visibility_acquire_turn_limit_rps = max(0.02, min(float(visibility_acquire_turn_limit_rps), self.params.max_angular_rps))
        self.far_fov_no_reverse_distance_m = max(self.params.staging_standoff_m + 0.20, float(far_fov_no_reverse_distance_m))
        self.final_tag_depth_m = max(0.12, float(final_tag_depth_m))
        self.final_tag_depth_tolerance_m = max(0.001, float(final_tag_depth_tolerance_m))
        # Longitudinal docking completion is defined in the AMR frame: the
        # rotation-centre-to-wall distance.  This is deliberately independent
        # of camera extrinsic calibration and is stored per AMR profile.
        self.final_base_wall_distance_m = max(0.20, float(final_base_wall_distance_m))
        self.final_base_wall_tolerance_m = max(0.005, min(0.05, float(final_base_wall_tolerance_m)))
        self.final_axis_gate_depth_m = max(
            self.final_tag_depth_m + self.final_tag_depth_tolerance_m + 0.05,
            float(final_axis_gate_depth_m),
        )
        self.centerline_lock_stable_steps = max(1, int(centerline_lock_stable_steps))
        self.yaw_lock_stable_steps = max(1, int(yaw_lock_stable_steps))
        self.centerline_hold_s = max(0.0, float(centerline_hold_s))
        self.yaw_hold_s = max(0.5, float(yaw_hold_s))
        # Real AMR STATE velocity never settles to mathematically exact zero.
        # YAW_HOLD should start immediately after the strict YAW_ALIGN hand-off
        # and tolerate short odometry/IMU flicker instead of resetting to 0 s.
        self.yaw_hold_stationary_linear_mps = max(0.005, float(yaw_hold_stationary_linear_mps))
        self.yaw_hold_stationary_angular_rps = max(0.010, float(yaw_hold_stationary_angular_rps))
        self.yaw_hold_violation_grace_s = max(0.10, float(yaw_hold_violation_grace_s))
        # While rotating in place the physical rotation centre should not walk
        # away from the already-verified frozen marker axis.  Guard the *raw*
        # current lateral estimate (not the lagging verification median) so a
        # real 8-10 mm drift cannot be hidden by old sub-millimetre samples.
        self.yaw_centerline_guard_m = max(0.0015, float(yaw_centerline_guard_m))
        self.yaw_centerline_guard_steps = max(1, int(yaw_centerline_guard_steps))
        self.verification_window = max(3, int(verification_window))
        if self.verification_window % 2 == 0:
            self.verification_window += 1
        # During the last leg, use the refreshed marker axis as a moving
        # cross-track target.  Corrections are deliberately small and bounded so
        # this remains one continuous forward motion rather than drive/stop/re-yaw.
        self.straight_recenter_enabled = bool(straight_recenter_enabled)
        self.straight_recenter_deadband_m = max(0.00002, float(straight_recenter_deadband_m))
        self.straight_recenter_lookahead_m = max(0.12, float(straight_recenter_lookahead_m))
        self.straight_recenter_max_heading_rad = math.radians(
            max(0.5, min(12.0, float(straight_recenter_max_heading_deg)))
        )
        self.straight_recenter_heading_gain = max(0.0, float(straight_recenter_heading_gain))
        self.straight_recenter_omega_limit_rps = max(
            0.0, min(float(straight_recenter_omega_limit_rps), self.params.max_angular_rps)
        )
        self.straight_recenter_yaw_deadband_rad = math.radians(
            max(0.0, float(straight_recenter_yaw_deadband_deg))
        )
        self.straight_camera_x_filter_window = max(3, int(straight_camera_x_filter_window))
        if self.straight_camera_x_filter_window % 2 == 0:
            self.straight_camera_x_filter_window += 1
        self.straight_camera_x_filter_alpha = float(
            np.clip(straight_camera_x_filter_alpha, 0.05, 1.0)
        )
        self.straight_recenter_omega_slew_rps2 = max(0.005, float(straight_recenter_omega_slew_rps2))
        self.straight_recenter_near_depth_m = max(
            self.final_tag_depth_m + self.final_tag_depth_tolerance_m,
            float(straight_recenter_near_depth_m),
        )
        self.straight_recenter_near_omega_limit_rps = max(
            0.0,
            min(
                float(straight_recenter_near_omega_limit_rps),
                self.straight_recenter_omega_limit_rps,
            ),
        )
        self.require_post_yaw_axis_refresh = bool(require_post_yaw_axis_refresh)
        self.straight_camera_x_trim_gain = max(0.0, float(straight_camera_x_trim_gain))
        self.straight_axis_trim_gain = max(0.0, float(straight_axis_trim_gain))
        self.straight_camera_x_deadband_m = max(0.00002, float(straight_camera_x_deadband_m))
        self.straight_precision_slow_error_m = max(0.003, float(straight_precision_slow_error_m))
        self.straight_precision_min_speed_scale = float(
            np.clip(straight_precision_min_speed_scale, 0.05, 1.0)
        )
        self.straight_drift_lateral_stop_m = max(
            self.centerline_recenter_tolerance_m, float(straight_drift_lateral_stop_m)
        )
        self.straight_drift_yaw_stop_rad = math.radians(max(1.0, float(straight_drift_yaw_stop_deg)))
        self.straight_drift_hold_s = max(0.20, float(straight_drift_hold_s))
        self.near_goal_recovery_reverse_distance_m = max(0.12, float(near_goal_recovery_reverse_distance_m))
        self.final_latched_lateral_tolerance_m = max(
            self.params.lateral_tolerance_m, float(final_latched_lateral_tolerance_m)
        )
        self.final_latched_yaw_tolerance_rad = math.radians(
            max(0.02, float(final_latched_yaw_tolerance_deg))
        )
        self.final_camera_x_tolerance_m = max(0.00005, float(final_camera_x_tolerance_m))
        self.final_rc_first_enabled = bool(final_rc_first_enabled)
        self.final_rc_lock_stable_steps = max(1, int(final_rc_lock_stable_steps))
        self.final_rc_lock_release_m = max(
            self.final_latched_lateral_tolerance_m + 0.0002,
            float(final_rc_lock_release_m),
        )
        # The mandatory near-field axis rebuild must happen after the chassis is
        # already reasonably centred and squared, but asking the long-range
        # LiDAR/RGB estimate to prove the final 0.1 mm target before that rebuild
        # is circular and can consume all remaining forward room.  Use a separate
        # 2 mm pre-sync capture band; once notify_near_axis_refresh_for_straight()
        # is called, the strict final_latched_lateral_tolerance_m applies again.
        self.pre_near_sync_rc_tolerance_m = max(
            self.final_latched_lateral_tolerance_m,
            float(pre_near_sync_rc_tolerance_m),
        )
        self.pre_near_sync_rc_release_m = max(
            self.pre_near_sync_rc_tolerance_m + 0.0005,
            float(pre_near_sync_rc_release_m),
        )
        self.pre_near_sync_rc_lock_stable_steps = max(2, int(pre_near_sync_rc_lock_stable_steps))
        self.final_rc_capture_max_heading_rad = math.radians(
            max(1.0, min(15.0, float(final_rc_capture_max_heading_deg)))
        )
        self.final_rc_capture_lookahead_m = max(0.035, min(0.40, float(final_rc_capture_lookahead_m)))
        self.final_rc_capture_omega_limit_rps = max(
            0.004,
            min(float(final_rc_capture_omega_limit_rps), self.params.max_angular_rps),
        )
        self.final_rc_capture_max_linear_mps = max(
            0.005,
            min(float(final_rc_capture_max_linear_mps), self.params.max_final_linear_mps),
        )
        self.final_axis_sync_after_yaw_enabled = bool(final_axis_sync_after_yaw_enabled)
        # Forward-coupled final alignment can keep translation continuous while
        # driving yaw toward zero and centring camera-X.  Production may choose
        # whether RC is an active steering target or only a terminal safety check.
        self.forward_coupled_alignment_enabled = bool(forward_coupled_alignment_enabled)
        self.forward_coupled_camera_enable_rc_m = max(
            self.final_latched_lateral_tolerance_m,
            float(forward_coupled_camera_enable_rc_m),
        )
        self.forward_coupled_camera_full_yaw_rad = math.radians(
            max(0.05, min(1.0, float(forward_coupled_camera_full_yaw_deg)))
        )
        self.forward_coupled_camera_zero_yaw_rad = math.radians(
            max(
                math.degrees(self.forward_coupled_camera_full_yaw_rad) + 0.10,
                min(3.0, float(forward_coupled_camera_zero_yaw_deg)),
            )
        )
        self.forward_coupled_hard_yaw_stop_rad = math.radians(
            max(2.0, min(8.0, float(forward_coupled_hard_yaw_stop_deg)))
        )
        self.forward_coupled_max_linear_mps = max(
            0.003,
            min(float(forward_coupled_max_linear_mps), self.params.max_final_linear_mps),
        )
        # Predictive camera+yaw approach.  Instead of chasing the *current* image
        # residual near the dock, estimate where the camera centre would arrive
        # at the final wall distance if the present heading were held:
        #   predicted_final_x = camera_x + remaining_range * tan(yaw).
        # Steering acts on that future miss while damping yaw toward zero.
        self.predictive_final_x_enabled = bool(predictive_final_x_enabled)
        self.predictive_final_x_gain = max(0.0, min(2.0, float(predictive_final_x_gain)))
        self.predictive_yaw_damping_gain = max(0.0, min(2.0, float(predictive_yaw_damping_gain)))
        self.predictive_final_x_tolerance_m = max(
            0.001, float(predictive_final_x_tolerance_m)
        )
        self.predictive_lock_stable_steps = max(2, int(predictive_lock_stable_steps))
        self.predictive_horizon_max_m = max(0.15, min(1.50, float(predictive_horizon_max_m)))

        # Frozen ArUco virtual-path controller.  The path is not accepted from a
        # single pose sample: a short stationary window must agree first.  Once
        # locked, the curve is fixed and only tracking errors are updated.
        self.hermite_path_enabled = bool(hermite_path_enabled)
        self.hermite_path_validation_samples = max(5, min(10, int(hermite_path_validation_samples)))
        self.hermite_path_lateral_span_m = max(0.003, float(hermite_path_lateral_span_m))
        self.hermite_path_yaw_span_rad = math.radians(max(0.2, float(hermite_path_yaw_span_deg)))
        self.hermite_path_camera_span_m = max(0.004, float(hermite_path_camera_span_m))
        self.hermite_path_max_initial_yaw_rad = math.radians(max(3.0, float(hermite_path_max_initial_yaw_deg)))
        self.hermite_path_merge_margin_m = max(0.05, float(hermite_path_merge_margin_m))
        self.hermite_path_no_gate_final_straight_m = max(0.10, float(hermite_path_no_gate_final_straight_m))
        self.hermite_path_validation_run_m = max(0.15, float(hermite_path_validation_run_m))
        self.hermite_path_validation_min_run_m = max(0.05, min(self.hermite_path_validation_run_m, float(hermite_path_validation_min_run_m)))
        self.hermite_path_validation_bad_steps = max(2, int(hermite_path_validation_bad_steps))
        self.hermite_path_max_reacquire = max(0, min(5, int(hermite_path_max_reacquire)))
        self.pure_pursuit_lookahead_far_m = max(0.20, float(pure_pursuit_lookahead_far_m))
        self.pure_pursuit_lookahead_mid_m = max(0.15, min(self.pure_pursuit_lookahead_far_m, float(pure_pursuit_lookahead_mid_m)))
        self.pure_pursuit_lookahead_near_m = max(0.10, min(self.pure_pursuit_lookahead_mid_m, float(pure_pursuit_lookahead_near_m)))
        self.pure_pursuit_heading_gain = max(0.0, min(2.0, float(pure_pursuit_heading_gain)))
        self.pure_pursuit_omega_limit_rps = max(0.010, min(self.params.max_angular_rps, float(pure_pursuit_omega_limit_rps)))
        self.path_lock_cross_track_m = max(0.003, float(path_lock_cross_track_m))
        self.path_lock_heading_rad = math.radians(max(0.15, float(path_lock_heading_deg)))
        # Narrow docking lane mode: finish all centring/yaw work before entry,
        # then keep angular velocity exactly zero for the protected final leg.
        # If geometry later drifts beyond a safe envelope, stop/abort instead
        # of trying to rotate inside a lane that may be only chassis-width wide.
        self.straight_only_final_enabled = bool(straight_only_final_enabled)
        self.straight_only_entry_gate_enabled = bool(straight_only_entry_gate_enabled)
        # Site-configurable ENTRY GATE measured as AMR rotation-centre -> dock wall.
        # Outside this distance camera-X+yaw may still steer; at/inside the gate
        # the robot must settle the entry tolerances before STRAIGHT LOCK.
        self.straight_only_entry_wall_distance_m = max(
            self.final_base_wall_distance_m + 0.05,
            float(straight_only_entry_wall_distance_m),
        )
        # The gate is the point where straight-only motion must already be ready,
        # not the point where alignment begins. Reserve approach distance outside
        # the user gate so yaw and camera-X can converge before crossing it.
        self.straight_only_pre_entry_align_buffer_m = max(
            0.15, float(straight_only_pre_entry_align_buffer_m)
        )
        self.straight_only_entry_stable_steps = max(2, int(straight_only_entry_stable_steps))
        self.straight_only_abort_lateral_m = max(
            self.final_latched_lateral_tolerance_m, float(straight_only_abort_lateral_m)
        )
        self.straight_only_abort_camera_x_m = max(
            self.final_camera_x_tolerance_m, float(straight_only_abort_camera_x_m)
        )
        self.straight_only_abort_yaw_rad = math.radians(
            max(math.degrees(self.final_latched_yaw_tolerance_rad), float(straight_only_abort_yaw_deg))
        )
        self.straight_only_abort_steps = max(2, int(straight_only_abort_steps))
        # v34: preferred final strategy for the real AMR.  First put the
        # physical rotation centre on the frozen marker-normal axis, then square
        # yaw in place, then lock that axis and drive the remaining distance
        # essentially straight.  Camera X remains an independent terminal
        # verification signal; it never steers the chassis during this leg.
        self.axis_yaw_straight_final_enabled = bool(axis_yaw_straight_final_enabled)
        self.final_straight_heading_deadband_rad = math.radians(
            max(0.02, float(final_straight_heading_deadband_deg))
        )
        self.final_straight_heading_release_rad = math.radians(
            max(
                math.degrees(self.final_straight_heading_deadband_rad) + 0.05,
                float(final_straight_heading_release_deg),
            )
        )
        self.final_straight_heading_hold_gain = max(0.0, float(final_straight_heading_hold_gain))
        self.final_straight_heading_hold_limit_rps = max(
            0.0, min(float(final_straight_heading_hold_limit_rps), self.params.max_angular_rps)
        )
        self.final_straight_rc_realign_m = max(
            self.final_latched_lateral_tolerance_m, float(final_straight_rc_realign_m)
        )
        self.final_straight_rc_realign_steps = max(2, int(final_straight_rc_realign_steps))
        self.final_rc_space_reserve_m = max(0.02, float(final_rc_space_reserve_m))
        self.final_rc_recovery_enabled = bool(final_rc_recovery_enabled)
        self.final_rc_recovery_min_reverse_m = max(0.10, float(final_rc_recovery_min_reverse_m))
        self.final_rc_recovery_max_reverse_m = max(
            self.final_rc_recovery_min_reverse_m,
            float(final_rc_recovery_max_reverse_m),
        )
        self.final_rc_recovery_speed_mps = max(
            0.005,
            min(float(final_rc_recovery_speed_mps), self.params.max_linear_mps),
        )
        self.final_rc_recovery_yaw_tolerance_rad = math.radians(
            max(0.10, min(2.0, float(final_rc_recovery_yaw_tolerance_deg)))
        )
        self.final_rc_recovery_max_attempts = max(0, int(final_rc_recovery_max_attempts))
        self.final_rc_space_trigger_steps = max(1, int(final_rc_space_trigger_steps))
        self.final_straight_realign_error_m = max(
            self.final_straight_realign_error_m,
            self.final_camera_x_tolerance_m,
            self.final_latched_lateral_tolerance_m,
        )
        self.final_success_hold_s = max(0.5, float(final_success_hold_s))
        self.too_close_revalidate_enabled = bool(too_close_revalidate_enabled)
        self.too_close_camera_margin_m = max(0.01, float(too_close_camera_margin_m))
        self.too_close_revalidate_max_attempts = max(0, min(3, int(too_close_revalidate_max_attempts)))

        self.phase = DockPhase.CENTERLINE_TURN
        self._success_count = 0
        self._centerline_lock_count = 0
        self._yaw_lock_count = 0
        self._yaw_centerline_guard_count = 0
        self._centerline_hold_started_at: float | None = None
        self._yaw_hold_started_at: float | None = None
        self._yaw_hold_violation_started_at: float | None = None
        self._straight_drift_started_at: float | None = None
        self._centerline_verified = False
        self._coarse_yaw_verified = False
        self._yaw_verified = False
        self._near_axis_refreshed = False
        self._near_axis_sync_hold_active = False
        self._precision_yaw_hold_started_at: float | None = None
        self._precision_yaw_lock_count = 0
        self._straight_axis_latched = False
        self._straight_latched_lateral_m: float | None = None
        self._straight_latched_yaw_rad: float | None = None
        self._precision_axis_refreshed = not self.require_post_yaw_axis_refresh
        self._verification_lateral_history: deque[float] = deque(maxlen=self.verification_window)
        self._verification_yaw_history: deque[float] = deque(maxlen=self.verification_window)
        self._verification_lateral_m: float | None = None
        self._verification_yaw_rad: float | None = None
        self._straight_camera_x_history: deque[float] = deque(maxlen=self.straight_camera_x_filter_window)
        self._straight_camera_x_filtered_m: float | None = None
        self._predicted_final_x_m: float | None = None
        self._predictive_lock_ready = False
        self._dock_path_locked = False
        self._dock_path_status = "ACQUIRING"
        self._dock_path_lateral_samples: deque[float] = deque(maxlen=self.hermite_path_validation_samples)
        self._dock_path_yaw_samples: deque[float] = deque(maxlen=self.hermite_path_validation_samples)
        self._dock_path_camera_samples: deque[float] = deque(maxlen=self.hermite_path_validation_samples)
        self._dock_path_acquire_steps = 0
        self._dock_path_start_wall_m: float | None = None
        self._dock_path_start_y_m: float = 0.0
        self._dock_path_start_yaw_rad: float = 0.0
        self._dock_path_start_camera_abs_m: float = 0.0
        self._dock_path_merge_run_m: float = 0.0
        self._dock_path_cross_track_m: float | None = None
        self._dock_path_heading_error_rad: float | None = None
        self._dock_path_lookahead_m: float | None = None
        self._dock_path_progress_m: float = 0.0
        self._dock_path_bad_steps = 0
        self._dock_path_reacquire_count = 0
        self._dock_path_validation_passed = False
        self._straight_last_omega_rps = 0.0
        self._straight_last_omega_time: float | None = None
        self._angle_was_reliable = True
        self._centerline_target_m: float | None = None
        self._direct_centerline_active = False
        self._recovery_attempts = 0
        self._recovery_target_m = self.params.staging_standoff_m
        self._recovery_reason = "none"
        self._precision_settle_steps = 0
        self._last_straight_du_abs_px: float | None = None
        self._too_close_revalidate_count = 0
        self._final_rc_locked = False
        self._final_rc_lock_count = 0
        self._final_yaw_zero_locked = False
        self._final_rc_recovery_active = False
        self._final_rc_recovery_target_wall_m: float | None = None
        self._final_rc_recovery_attempts = 0
        self._final_space_shortage_count = 0
        self._final_straight_rc_drift_count = 0
        self._straight_only_locked = False
        self._straight_only_entry_count = 0
        self._straight_only_abort_count = 0
        self._final_hold_alignment_violation_started_at: float | None = None

    def reset(self) -> None:
        self.phase = DockPhase.CENTERLINE_TURN
        self._success_count = 0
        self._centerline_lock_count = 0
        self._yaw_lock_count = 0
        self._yaw_centerline_guard_count = 0
        self._centerline_hold_started_at = None
        self._yaw_hold_started_at = None
        self._yaw_hold_violation_started_at = None
        self._straight_drift_started_at = None
        self._centerline_verified = False
        self._coarse_yaw_verified = False
        self._yaw_verified = False
        self._near_axis_refreshed = False
        self._near_axis_sync_hold_active = False
        self._precision_yaw_hold_started_at = None
        self._precision_yaw_lock_count = 0
        self._straight_axis_latched = False
        self._straight_latched_lateral_m = None
        self._straight_latched_yaw_rad = None
        self._precision_axis_refreshed = not self.require_post_yaw_axis_refresh
        self._verification_lateral_history.clear()
        self._verification_yaw_history.clear()
        self._verification_lateral_m = None
        self._verification_yaw_rad = None
        self._reset_straight_steering_filter()
        self._angle_was_reliable = True
        self._centerline_target_m = None
        self._direct_centerline_active = False
        self._recovery_attempts = 0
        self._recovery_target_m = self.params.staging_standoff_m
        self._recovery_reason = "none"
        self._precision_settle_steps = 0
        self._last_straight_du_abs_px = None
        self._too_close_revalidate_count = 0
        self._final_rc_locked = False
        self._final_rc_lock_count = 0
        self._final_yaw_zero_locked = False
        self._final_rc_recovery_active = False
        self._final_rc_recovery_target_wall_m = None
        self._final_rc_recovery_attempts = 0
        self._final_space_shortage_count = 0
        self._final_straight_rc_drift_count = 0
        self._straight_only_locked = False
        self._straight_only_entry_count = 0
        self._straight_only_abort_count = 0
        self._final_hold_alignment_violation_started_at = None
        self._reset_docking_path(clear_reacquire=True)

    def abort(self) -> VelocityCommand:
        self._near_axis_sync_hold_active = False
        self.phase = DockPhase.ABORTED
        return VelocityCommand(0.0, 0.0)

    @property
    def centerline_hold_elapsed_s(self) -> float:
        if self._centerline_hold_started_at is None:
            return 0.0
        return max(0.0, time.monotonic() - self._centerline_hold_started_at)

    @property
    def yaw_hold_elapsed_s(self) -> float:
        if self._yaw_hold_started_at is None:
            return 0.0
        return max(0.0, time.monotonic() - self._yaw_hold_started_at)

    @property
    def verification_lateral_m(self) -> float | None:
        return self._verification_lateral_m

    @property
    def verification_yaw_rad(self) -> float | None:
        return self._verification_yaw_rad

    @property
    def centerline_verified(self) -> bool:
        return bool(self._centerline_verified)

    @property
    def yaw_verified(self) -> bool:
        return bool(self._yaw_verified)

    @property
    def straight_axis_latched(self) -> bool:
        return bool(self._straight_axis_latched)

    @property
    def straight_only_locked(self) -> bool:
        return bool(self._straight_only_locked)

    @property
    def straight_only_entry_gate_wall_distance_m(self) -> float:
        return float(self.straight_only_entry_wall_distance_m)

    @property
    def predicted_final_x_m(self) -> float | None:
        return self._predicted_final_x_m

    @property
    def predictive_lock_ready(self) -> bool:
        return bool(self._predictive_lock_ready)

    @property
    def docking_path_locked(self) -> bool:
        return bool(self._dock_path_locked)

    @property
    def docking_path_status(self) -> str:
        return str(self._dock_path_status)

    @property
    def docking_path_cross_track_m(self) -> float | None:
        return self._dock_path_cross_track_m

    @property
    def docking_path_heading_error_rad(self) -> float | None:
        return self._dock_path_heading_error_rad

    @property
    def docking_path_lookahead_m(self) -> float | None:
        return self._dock_path_lookahead_m

    @property
    def docking_path_progress_m(self) -> float:
        return float(self._dock_path_progress_m)

    @property
    def docking_path_reacquire_count(self) -> int:
        return int(self._dock_path_reacquire_count)

    @property
    def docking_path_validation_passed(self) -> bool:
        return bool(self._dock_path_validation_passed)

    @property
    def final_rc_locked(self) -> bool:
        return bool(self._final_rc_locked)

    @property
    def final_yaw_zero_locked(self) -> bool:
        return bool(self._final_yaw_zero_locked)

    @property
    def near_axis_sync_hold_active(self) -> bool:
        return bool(self._near_axis_sync_hold_active)

    def begin_near_axis_sync_hold(self) -> None:
        """Latch a stationary hold while the live layer rebuilds the near axis.

        Once the near-axis measurement starts, noisy verification yaw must not
        bounce the controller back into PRECISION_YAW_ALIGN and consume the
        sampling timeout.  The live layer owns the hold until it either accepts
        the fresh axis (notify_near_axis_refresh_for_straight) or aborts.
        """

        self._near_axis_sync_hold_active = True
        self._straight_axis_latched = False
        self._reset_straight_steering_filter()
        self.phase = DockPhase.STRAIGHT_APPROACH

    def notify_world_axis_refresh_for_straight(self) -> None:
        """Accept the mandatory post-yaw axis refresh and release final approach.

        The fusion anchor is replaced outside this controller.  Clear only the
        robust verification history so the next frame reflects the refreshed
        marker centre axis immediately.  The coarse centreline/yaw result stays
        latched, and the refreshed axis becomes the reference for the guided
        rotation-centre-first approach that follows.
        """

        self._clear_verification_pose()
        self._reset_straight_steering_filter()
        self._straight_drift_started_at = None
        self._straight_latched_lateral_m = None
        self._straight_latched_yaw_rad = None
        self._precision_axis_refreshed = True
        self._final_rc_locked = False
        self._final_rc_lock_count = 0
        self._final_yaw_zero_locked = False
        self._final_space_shortage_count = 0
        self.phase = DockPhase.STRAIGHT_APPROACH

    def notify_near_axis_refresh_for_straight(self) -> None:
        """Accept the near-field camera/axis sync refresh and re-verify geometry.

        A fresh map-frame marker axis can move by several millimetres.  Any old
        RC/yaw precision locks are therefore invalidated, then the controller
        recaptures RC <=2 mm and yaw ~=0 before camera trim resumes.
        """

        self._near_axis_refreshed = True
        self._near_axis_sync_hold_active = False
        self._clear_verification_pose()
        self._straight_drift_started_at = None
        self._final_rc_locked = False
        self._final_rc_lock_count = 0
        self._final_yaw_zero_locked = False
        self._straight_axis_latched = False
        self._yaw_verified = False
        self._reset_straight_steering_filter()
        self.phase = DockPhase.STRAIGHT_APPROACH

    @property
    def straight_camera_x_filtered_m(self) -> float | None:
        return self._straight_camera_x_filtered_m

    @property
    def final_geometry_base_target_m(self) -> float:
        """Configured final rotation-centre-to-wall target.

        Kept under the existing telemetry field name for compatibility.  The
        target is no longer inferred from camera depth/extrinsics.
        """

        return float(self.final_base_wall_distance_m)

    def _wall_distance(self, observation: VisualDockObservation) -> float:
        wall = observation.wall_distance_m
        if wall is not None and math.isfinite(float(wall)) and float(wall) > 0.0:
            return float(wall)
        return float(observation.base_distance_m)

    def _final_range_remaining(self, observation: VisualDockObservation) -> float:
        return max(0.0, self._wall_distance(observation) - self.final_base_wall_distance_m)

    def _reset_straight_steering_filter(self) -> None:
        self._straight_camera_x_history.clear()
        self._straight_camera_x_filtered_m = None
        self._predicted_final_x_m = None
        self._predictive_lock_ready = False
        self._straight_last_omega_rps = 0.0
        self._straight_last_omega_time = None

    def _filtered_straight_camera_x(self, raw_camera_x_m: float) -> float:
        """Robust final-leg camera-X used for steering *and* terminal gating.

        A single-frame camera residual is noisy at the working distance, so the
        short median + EMA is the canonical
        final camera residual for both steering and the terminal gate.  Raw
        camera-X remains in telemetry for diagnostics.
        """

        raw = float(raw_camera_x_m)
        self._straight_camera_x_history.append(raw)
        median = float(np.median(np.asarray(self._straight_camera_x_history, dtype=float)))
        if self._straight_camera_x_filtered_m is None:
            filtered = median
        else:
            alpha = self.straight_camera_x_filter_alpha
            filtered = alpha * median + (1.0 - alpha) * self._straight_camera_x_filtered_m
        self._straight_camera_x_filtered_m = float(filtered)
        return float(filtered)

    def _slew_limit_straight_omega(
        self,
        target_omega_rps: float,
        tag_depth_m: float,
        *,
        cap_override_rps: float | None = None,
    ) -> float:
        """Bound final steering magnitude and how quickly its sign can reverse.

        ``cap_override_rps`` is used only by the rotation-centre capture mode.
        Camera-trim mode keeps the tighter near-field cap so optical noise cannot
        reintroduce the left/right wag seen in the field logs.
        """

        now = time.monotonic()
        if cap_override_rps is None:
            cap = self.straight_recenter_omega_limit_rps
            if float(tag_depth_m) <= self.straight_recenter_near_depth_m:
                cap = min(cap, self.straight_recenter_near_omega_limit_rps)
        else:
            cap = min(self.params.max_angular_rps, max(0.0, float(cap_override_rps)))
        target = float(np.clip(target_omega_rps, -cap, cap))
        if self._straight_last_omega_time is None:
            dt = 0.05
        else:
            dt = float(np.clip(now - self._straight_last_omega_time, 0.01, 0.20))
        max_delta = self.straight_recenter_omega_slew_rps2 * dt
        previous = float(self._straight_last_omega_rps)
        output = float(np.clip(target, previous - max_delta, previous + max_delta))
        self._straight_last_omega_rps = output
        self._straight_last_omega_time = now
        return output

    def _reset_docking_path(self, *, clear_reacquire: bool = False) -> None:
        """Discard the virtual path without changing the frozen marker axis.

        A validation failure rebuilds only the local Hermite path from a new
        robust 5-10 frame window; it does not continuously move the marker axis.
        """
        self._dock_path_locked = False
        self._dock_path_status = "ACQUIRING"
        self._dock_path_lateral_samples.clear()
        self._dock_path_yaw_samples.clear()
        self._dock_path_camera_samples.clear()
        self._dock_path_acquire_steps = 0
        self._dock_path_start_wall_m = None
        self._dock_path_start_y_m = 0.0
        self._dock_path_start_yaw_rad = 0.0
        self._dock_path_start_camera_abs_m = 0.0
        self._dock_path_merge_run_m = 0.0
        self._dock_path_cross_track_m = None
        self._dock_path_heading_error_rad = None
        self._dock_path_lookahead_m = None
        self._dock_path_progress_m = 0.0
        self._dock_path_bad_steps = 0
        self._dock_path_validation_passed = False
        if clear_reacquire:
            self._dock_path_reacquire_count = 0

    def _try_lock_docking_path(
        self,
        observation: VisualDockObservation,
        lateral_m: float,
        yaw_rad: float,
        camera_x_m: float,
    ) -> bool:
        """Collect a robust stationary window and freeze one Hermite path.

        ``lateral_m`` is the controller's marker-axis error.  The geometric path
        coordinate uses y=-lateral so its steering sign matches the existing
        axis controller (positive lateral historically requests positive yaw).
        """
        if not self.hermite_path_enabled:
            self._dock_path_locked = True
            self._dock_path_status = "DISABLED"
            return True
        if self._dock_path_locked:
            return True

        self._dock_path_acquire_steps += 1
        self._dock_path_lateral_samples.append(float(lateral_m))
        self._dock_path_yaw_samples.append(wrap_angle(float(yaw_rad)))
        self._dock_path_camera_samples.append(float(camera_x_m))
        need = self.hermite_path_validation_samples
        if len(self._dock_path_lateral_samples) < need:
            self._dock_path_status = f"ACQUIRING {len(self._dock_path_lateral_samples)}/{need}"
            return False

        lat = np.asarray(self._dock_path_lateral_samples, dtype=float)
        yaw = np.unwrap(np.asarray(self._dock_path_yaw_samples, dtype=float))
        cam = np.asarray(self._dock_path_camera_samples, dtype=float)
        lat_span = float(np.ptp(lat))
        yaw_span = float(np.ptp(yaw))
        cam_span = float(np.ptp(cam))
        lat_med = float(np.median(lat))
        yaw_med = wrap_angle(float(np.median(yaw)))
        cam_med = float(np.median(cam))

        stable = bool(
            lat_span <= self.hermite_path_lateral_span_m
            and yaw_span <= self.hermite_path_yaw_span_rad
            and cam_span <= self.hermite_path_camera_span_m
            and abs(yaw_med) <= self.hermite_path_max_initial_yaw_rad
        )
        if not stable:
            self._dock_path_status = (
                f"UNSTABLE lat={1000.0*lat_span:.1f}mm "
                f"yaw={math.degrees(yaw_span):.2f}deg cam={1000.0*cam_span:.1f}mm"
            )
            # Keep a rolling window.  Fail closed only after ~3 windows worth of
            # samples; transient ArUco noise should get a chance to settle.
            if self._dock_path_acquire_steps >= 3 * need:
                self._recovery_reason = "docking-path-acquisition-unstable"
            return False

        wall = self._wall_distance(observation)
        if self.straight_only_entry_gate_enabled:
            merge_wall = self.straight_only_entry_wall_distance_m + self.hermite_path_merge_margin_m
        else:
            # No hard ENTRY GATE: finish the curve early, then track the frozen
            # ArUco centreline as a straight path for the final configured leg.
            merge_wall = self.final_base_wall_distance_m + self.hermite_path_no_gate_final_straight_m
        merge_run = max(0.15, wall - merge_wall)
        merge_run = min(max(0.15, self._final_range_remaining(observation)), merge_run)

        self._dock_path_start_wall_m = float(wall)
        self._dock_path_start_y_m = -float(lat_med)
        self._dock_path_start_yaw_rad = float(yaw_med)
        self._dock_path_start_camera_abs_m = abs(float(cam_med))
        self._dock_path_merge_run_m = float(merge_run)
        self._dock_path_locked = True
        self._dock_path_status = "LOCKED_VALIDATING"
        self._dock_path_bad_steps = 0
        self._dock_path_validation_passed = False
        return True

    @staticmethod
    def _hermite_basis(t: float) -> tuple[float, float, float, float, float, float, float, float]:
        t = float(np.clip(t, 0.0, 1.0))
        t2 = t * t
        t3 = t2 * t
        h00 = 2.0 * t3 - 3.0 * t2 + 1.0
        h10 = t3 - 2.0 * t2 + t
        h01 = -2.0 * t3 + 3.0 * t2
        h11 = t3 - t2
        dh00 = 6.0 * t2 - 6.0 * t
        dh10 = 3.0 * t2 - 4.0 * t + 1.0
        dh01 = -6.0 * t2 + 6.0 * t
        dh11 = 3.0 * t2 - 2.0 * t
        return h00, h10, h01, h11, dh00, dh10, dh01, dh11

    def _hermite_xy_heading(self, t: float) -> tuple[float, float, float]:
        """Evaluate frozen curve in dock-path coordinates (x forward, y left)."""
        length = max(0.15, float(self._dock_path_merge_run_m))
        y0 = float(self._dock_path_start_y_m)
        yaw0 = float(np.clip(self._dock_path_start_yaw_rad, -self.hermite_path_max_initial_yaw_rad, self.hermite_path_max_initial_yaw_rad))
        # P0=(0,y0), P1=(length,0).  Both endpoint tangent magnitudes are tied
        # to curve length; endpoint heading at P1 is exactly the marker normal.
        m0x = length
        m0y = length * math.tan(yaw0)
        m1x = length
        m1y = 0.0
        h00,h10,h01,h11,dh00,dh10,dh01,dh11 = self._hermite_basis(t)
        x = h10*m0x + h01*length + h11*m1x
        y = h00*y0 + h10*m0y + h11*m1y
        dx = dh10*m0x + dh01*length + dh11*m1x
        dy = dh00*y0 + dh10*m0y + dh11*m1y
        heading = math.atan2(dy, max(1e-9, dx))
        return float(x), float(y), wrap_angle(float(heading))

    def _hermite_at_x(self, x_query_m: float) -> tuple[float, float, float]:
        """Return path x/y/heading at requested forward progress.

        Beyond the Hermite merge point, the virtual ArUco path is the frozen
        marker-normal centreline y=0, heading=0 all the way to dock.
        """
        length = max(0.15, float(self._dock_path_merge_run_m))
        q = max(0.0, float(x_query_m))
        if q >= length:
            return q, 0.0, 0.0
        lo, hi = 0.0, 1.0
        for _ in range(24):
            mid = 0.5*(lo+hi)
            x,_,_ = self._hermite_xy_heading(mid)
            if x < q:
                lo = mid
            else:
                hi = mid
        return self._hermite_xy_heading(0.5*(lo+hi))

    def _pure_pursuit_lookahead(self, wall_distance_m: float) -> float:
        if self.straight_only_entry_gate_enabled:
            to_gate = float(wall_distance_m) - self.straight_only_entry_wall_distance_m
        else:
            to_gate = float(wall_distance_m) - self.final_base_wall_distance_m
        if to_gate > 0.70:
            return self.pure_pursuit_lookahead_far_m
        if to_gate > 0.35:
            return self.pure_pursuit_lookahead_mid_m
        return self.pure_pursuit_lookahead_near_m

    def _docking_path_tracking(
        self,
        observation: VisualDockObservation,
        lateral_m: float,
        yaw_rad: float,
        camera_x_m: float,
    ) -> tuple[float, float, float, float, float]:
        """Return (cross_track, heading_error, alpha, lookahead, progress)."""
        if self._dock_path_start_wall_m is None:
            return 0.0, 0.0, 0.0, self.pure_pursuit_lookahead_mid_m, 0.0
        wall = self._wall_distance(observation)
        progress = max(0.0, float(self._dock_path_start_wall_m) - wall)
        # Controller lateral sign is opposite the standard path y coordinate.
        current_y = -float(lateral_m)
        _, path_y, path_heading = self._hermite_at_x(progress)
        lookahead = self._pure_pursuit_lookahead(wall)
        target_x = progress + lookahead
        _, target_y, _target_heading = self._hermite_at_x(target_x)
        dx = max(0.03, target_x - progress)
        dy = float(target_y - current_y)
        target_bearing = math.atan2(dy, dx)
        alpha = wrap_angle(target_bearing - float(yaw_rad))
        cross_track = float(current_y - path_y)
        # Heading tracking is measured against the path tangent at the robot's
        # current progress, not the tangent at the look-ahead point.  Using the
        # future tangent falsely reports several degrees of error even when the
        # robot lies exactly on the Hermite curve.
        heading_error = wrap_angle(float(path_heading) - float(yaw_rad))
        self._dock_path_cross_track_m = cross_track
        self._dock_path_heading_error_rad = heading_error
        self._dock_path_lookahead_m = float(lookahead)
        self._dock_path_progress_m = float(progress)

        # First 20-30 cm are a validation zone.  A frozen path should make live
        # marker-centre and heading errors trend down.  Severe divergence stops
        # immediately; failure at the end of the zone discards and reacquires.
        if not self._dock_path_validation_passed:
            severe = bool(
                abs(float(camera_x_m)) > max(0.080, self._dock_path_start_camera_abs_m + 0.030)
                or abs(heading_error) > math.radians(5.0)
                or abs(float(yaw_rad)) > math.radians(25.0)
                or abs(cross_track) > 0.050
            )
            if progress >= self.hermite_path_validation_min_run_m and severe:
                self._dock_path_bad_steps += 1
            else:
                self._dock_path_bad_steps = max(0, self._dock_path_bad_steps - 1)

            if self._dock_path_bad_steps >= self.hermite_path_validation_bad_steps:
                self._dock_path_status = "VALIDATION_DIVERGED"
            elif progress >= self.hermite_path_validation_run_m:
                camera_ok = abs(float(camera_x_m)) <= max(0.012, 0.85*self._dock_path_start_camera_abs_m)
                # A valid merge curve may intentionally use more yaw in its
                # middle section than at the start.  Validate yaw *relative to
                # the path tangent* instead of requiring absolute yaw to fall
                # monotonically.
                tracking_ok = abs(cross_track) <= 0.020 and abs(heading_error) <= math.radians(2.0)
                if camera_ok and tracking_ok:
                    self._dock_path_validation_passed = True
                    self._dock_path_status = "LOCKED_VALID"
                else:
                    self._dock_path_status = "VALIDATION_NO_IMPROVEMENT"
        return cross_track, heading_error, alpha, float(lookahead), float(progress)

    def _clear_verification_pose(self) -> None:
        self._verification_lateral_history.clear()
        self._verification_yaw_history.clear()
        self._verification_lateral_m = None
        self._verification_yaw_rad = None

    def _reset_alignment_holds(self, *, clear_straight_latch: bool = True) -> None:
        self._centerline_lock_count = 0
        self._yaw_lock_count = 0
        self._yaw_centerline_guard_count = 0
        self._centerline_hold_started_at = None
        self._yaw_hold_started_at = None
        self._yaw_hold_violation_started_at = None
        self._straight_drift_started_at = None
        if clear_straight_latch:
            self._centerline_verified = False
            self._coarse_yaw_verified = False
            self._yaw_verified = False
            self._near_axis_refreshed = False
            self._precision_yaw_hold_started_at = None
            self._precision_yaw_lock_count = 0
            self._straight_axis_latched = False
            self._straight_latched_lateral_m = None
            self._straight_latched_yaw_rad = None
            self._precision_axis_refreshed = not self.require_post_yaw_axis_refresh
            self._straight_only_locked = False
            self._straight_only_entry_count = 0
            self._straight_only_abort_count = 0
            self._final_hold_alignment_violation_started_at = None
            self._reset_docking_path(clear_reacquire=False)

    def _update_verification_pose(self, lateral: float, yaw: float) -> tuple[float, float]:
        """Robust pose used only for phase verification, never active steering.

        The live camera/LiDAR fusion can jump a few millimetres for one frame.
        A short median window prevents that single sample from knocking an AMR
        that is physically stationary off the verified marker centre axis.
        """

        lateral = float(lateral)
        yaw = wrap_angle(float(yaw))
        self._verification_lateral_history.append(lateral)
        self._verification_yaw_history.append(yaw)
        self._verification_lateral_m = float(np.median(np.asarray(self._verification_lateral_history, dtype=float)))
        yaw_ref = yaw
        yaw_values = np.asarray(
            [yaw_ref + wrap_angle(float(value) - yaw_ref) for value in self._verification_yaw_history],
            dtype=float,
        )
        self._verification_yaw_rad = wrap_angle(float(np.median(yaw_values)))
        return self._verification_lateral_m, self._verification_yaw_rad

    @staticmethod
    def _estimated_yaw(observation: VisualDockObservation) -> float:
        return wrap_angle(-observation.pitch_error_rad)

    def _estimated_lateral(self, observation: VisualDockObservation) -> float:
        """Fallback base-centre lateral estimate from DU/pitch + mount offset."""

        yaw = self._estimated_yaw(observation)
        bearing = math.atan2(observation.du_px, max(1.0, observation.fx_px))
        camera_x = (
            observation.base_distance_m
            - self.camera_forward_m * math.cos(yaw)
            + self.camera_left_m * math.sin(yaw)
        )
        ray_direction = math.pi + yaw + self.camera_yaw_rad - bearing
        camera_y = camera_x * math.tan(ray_direction)
        return (
            camera_y
            + self.camera_forward_m * math.sin(yaw)
            + self.camera_left_m * math.cos(yaw)
        )

    def _control_pose(self, observation: VisualDockObservation) -> tuple[float, float]:
        """Return centreline error y and yaw error used by the controller."""

        if observation.fused_lateral_m is not None and observation.fused_yaw_rad is not None:
            return (
                float(observation.fused_lateral_m),
                wrap_angle(float(observation.fused_yaw_rad)),
            )
        if self.require_marker_axis_pose:
            raise RuntimeError("marker-axis pose is required for geometric docking")
        return self._estimated_lateral(observation), self._estimated_yaw(observation)

    def _centerline_min_target_m(self) -> float:
        """Nearest allowed centreline hand-off distance.

        With ENTRY GATE enabled, the initial frozen-axis intercept must finish
        *before* the user gate, leaving a pre-entry runway for camera-X + yaw
        coupled alignment. This makes a 1.00 m gate mean "straight by 1.00 m"
        rather than "start trying to align at 1.00 m".
        """

        base_min = self.params.goal_standoff_m + self.centerline_final_clearance_m
        if self.straight_only_final_enabled and self.straight_only_entry_gate_enabled:
            base_min = max(
                base_min,
                self.straight_only_entry_wall_distance_m
                + self.straight_only_pre_entry_align_buffer_m,
            )
        return float(base_min)

    def _plan_centerline_target(
        self,
        observation: VisualDockObservation,
        lateral: float,
    ) -> bool:
        """Latch the earliest safe intercept on the tag centreline.

        The previous planner capped the intercept at ``staging_standoff_m``.
        That made the AMR spend the first part of a long approach on a shallow
        heading and then appear to "turn onto the axis" only near a particular
        distance.  We instead choose the nearest reachable point on y=0 from
        the *current* camera-derived pose, subject only to the configured
        maximum intercept heading and the final-clearance reserve.  Coarse and
        precise PnP share this same latched target, so there is no distance-
        triggered replanning kink when precise axis pose becomes available.
        """

        p = self.params
        min_target = self._centerline_min_target_m()
        if observation.base_distance_m <= min_target + 0.03:
            return False

        required_dx = max(
            self.centerline_min_run_m,
            abs(lateral)
            / max(math.tan(self.centerline_max_heading_rad), 1e-6)
            * 1.10,
        )
        target = max(min_target, observation.base_distance_m - required_dx)
        dx = observation.base_distance_m - target
        if dx <= 0.05:
            return False
        desired = math.atan2(lateral, dx)
        if abs(desired) > self.centerline_max_heading_rad + math.radians(2.0):
            return False
        self._centerline_target_m = target
        return True

    def _startup_centerline_heading(
        self,
        observation: VisualDockObservation,
        lateral: float,
    ) -> float:
        """Use the same latched centreline target from the first usable PnP frame."""

        if self._centerline_target_m is None:
            if not self._plan_centerline_target(observation, lateral):
                return 0.0
        assert self._centerline_target_m is not None
        dx = max(observation.base_distance_m - self._centerline_target_m, 1e-6)
        return float(
            np.clip(
                math.atan2(lateral, dx),
                -self.centerline_max_heading_rad,
                self.centerline_max_heading_rad,
            )
        )

    def _centerline_heading(
        self,
        observation: VisualDockObservation,
        lateral: float,
    ) -> float:
        if self._centerline_target_m is None:
            if not self._plan_centerline_target(observation, lateral):
                return 0.0
        assert self._centerline_target_m is not None
        dx = max(observation.base_distance_m - self._centerline_target_m, 1e-6)
        return math.atan2(lateral, dx)

    def _centerline_straight_drive_command(
        self,
        observation: VisualDockObservation,
        lateral: float,
    ) -> VelocityCommand:
        """Drive the already-selected intercept without curving the chassis.

        The centreline phase is intentionally turn-then-straight.  Once the
        chassis has reached the safest intercept heading (or FOV prevents any
        further outward rotation), yaw is frozen and forward translation alone
        moves the AMR rotation centre onto the marker normal axis.
        """

        if self._centerline_target_m is None:
            if not self._plan_centerline_target(observation, lateral):
                return self._begin_recovery(observation)
        assert self._centerline_target_m is not None
        intercept_distance = math.hypot(
            observation.base_distance_m - self._centerline_target_m,
            lateral,
        )
        v = min(self.params.max_linear_mps, self.centerline_drive_gain * intercept_distance)

        # Brake progressively for the final few centimetres of the *first*
        # centreline intercept so the rotation centre can settle near 0 mm
        # rather than crossing the axis at full 0.10 m/s.  This costs only a
        # fraction of a second but materially reduces the hand-off residual.
        sin_yaw = math.sin(float(observation.fused_yaw_rad or 0.0))
        if abs(sin_yaw) > 1e-4:
            forward_to_axis = float(lateral) / sin_yaw
            if 0.0 < forward_to_axis < 0.08:
                v = min(v, max(0.006, 0.65 * forward_to_axis))
        return self._curve_with_fov_priority(observation, v, 0.0)

    def _direct_centerline_command(
        self,
        observation: VisualDockObservation,
        lateral: float,
        yaw: float,
    ) -> VelocityCommand:
        """Low-curvature forward merge onto the initial frozen marker axis.

        This is used only when startup geometry is already close enough that an
        in-place intercept turn would waste side clearance.  The robot advances
        while a small bounded yaw gradually removes rotation-centre lateral
        error.  If the geometry grows beyond the narrow-entry envelope, control
        falls back to the ordinary turn-then-straight intercept.
        """

        if (
            not self.direct_centerline_enabled
            or abs(float(lateral)) > 1.35 * self.direct_centerline_max_lateral_m
            or abs(float(yaw)) > 1.50 * self.direct_centerline_max_yaw_rad
        ):
            self._direct_centerline_active = False
            self._centerline_target_m = None
            self.phase = DockPhase.CENTERLINE_TURN
            return VelocityCommand(0.0, 0.0)

        # For local marker-axis kinematics dy/ds=-sin(yaw), a positive lateral
        # error needs a positive heading.  A finite look-ahead keeps the path
        # car-like and prevents the sharp heading changes of a near intercept.
        desired_yaw = math.atan2(float(lateral), self.direct_centerline_lookahead_m)
        desired_yaw = float(np.clip(
            desired_yaw,
            -self.direct_centerline_max_yaw_rad,
            self.direct_centerline_max_yaw_rad,
        ))
        heading_error = wrap_angle(desired_yaw - float(yaw))
        omega = clamp(
            self.direct_centerline_heading_gain * heading_error,
            -self.direct_centerline_omega_limit_rps,
            self.direct_centerline_omega_limit_rps,
        )

        longitudinal_room = max(
            0.0,
            observation.base_distance_m
            - self._centerline_min_target_m(),
        )
        v = min(
            self.direct_centerline_max_linear_mps,
            self.centerline_drive_gain * max(0.0, longitudinal_room),
        )
        # Keep enough authority to centre the base without rushing through the
        # 1 mm hand-off.  Slow progressively inside the last few centimetres.
        lateral_abs = abs(float(lateral))
        if lateral_abs < 0.020:
            v *= max(0.28, min(1.0, lateral_abs / 0.020 + 0.18))
        if longitudinal_room <= 0.02:
            v = 0.0
        return self._curve_with_fov_priority(observation, v, omega)

    def _turn_pushes_tag_outward(
        self,
        observation: VisualDockObservation,
        omega: float,
    ) -> bool:
        """Return True only when this yaw command moves the tag farther to its current image side."""

        bearing = float(observation.image_bearing_rad)
        return bool(abs(bearing) > math.radians(0.25) and abs(omega) > 1e-6 and bearing * omega > 0.0)

    def centerline_forward_converges(self, observation: VisualDockObservation) -> bool:
        """Return True when straight forward motion reduces marker-axis error.

        FOV is only a visibility constraint.  During the centreline intercept
        the robot can already be pointed diagonally toward the marker-normal
        axis, so once an outward yaw is clipped at the image boundary the
        correct action is often to keep that heading and translate straight.
        Reversing or turning back toward the optical centre would throw away
        the geometric intercept that is actively reducing the base-centre
        lateral error.

        The local marker-axis kinematics are ``dy/ds = -sin(yaw)``.  Do not use
        a fixed 5 cm look-ahead here: close to the axis that look-ahead crosses
        past zero and falsely reports divergence (the 2026-09-07 live run did
        exactly this at about 8 mm).  Instead solve the exact forward distance
        to the zero crossing and verify that it lies ahead and before the
        protected final zone.
        """

        try:
            lateral, yaw = self._control_pose(observation)
        except RuntimeError:
            return False
        if not (math.isfinite(lateral) and math.isfinite(yaw)):
            return False
        if abs(lateral) <= self.centerline_lock_tolerance_m:
            return True
        sin_yaw = math.sin(yaw)
        if abs(sin_yaw) < 1e-4:
            return False
        forward_to_axis = lateral / sin_yaw
        max_forward = max(
            0.0,
            observation.base_distance_m
            - self._centerline_min_target_m(),
        )
        return bool(0.0 < forward_to_axis <= max_forward + 0.02)

    def centerline_current_heading_intercept(
        self,
        observation: VisualDockObservation,
    ) -> tuple[float, float] | None:
        """Return ``(forward_distance, target_axis_distance)`` for current yaw.

        This is used by the camera/FOV layer while CENTERLINE_TURN is still in
        progress.  If the current chassis heading can already intersect the
        marker-normal axis before the protected final zone, the camera layer
        can reserve enough image room for that *whole* straight segment and
        stop the turn before the marker is pushed too close to the image edge.
        """

        try:
            lateral, yaw = self._control_pose(observation)
        except RuntimeError:
            return None
        if not (math.isfinite(lateral) and math.isfinite(yaw)):
            return None
        tan_yaw = math.tan(yaw)
        if abs(tan_yaw) < 1e-4:
            return None
        axial_run = lateral / tan_yaw
        # Close to the frozen axis, a perfectly valid final intercept can be
        # only a few centimetres (or millimetres) ahead.  Rejecting every run
        # below 5 cm caused the live controller to throw away a converging
        # heading at ~3 mm lateral error and enter repeated FOV replans.  Keep
        # a small numerical floor instead; the protected final-zone check below
        # still prevents driving beyond the allowed longitudinal reserve.
        if axial_run <= 0.005:
            return None
        min_target = self.params.goal_standoff_m + self.centerline_final_clearance_m
        target = observation.base_distance_m - axial_run
        if target < min_target:
            return None
        forward_distance = math.hypot(axial_run, lateral)
        if not math.isfinite(forward_distance) or forward_distance <= 0.005:
            return None
        return float(forward_distance), float(target)

    def latch_centerline_current_heading(self, observation: VisualDockObservation) -> bool:
        """Freeze the current FOV-safe yaw as the straight intercept heading."""

        intercept = self.centerline_current_heading_intercept(observation)
        if intercept is None:
            return False
        _forward_distance, target = intercept
        self._centerline_target_m = float(target)
        self.phase = DockPhase.CENTERLINE_DRIVE
        return True

    def _limit_turn_to_keep_tag_visible(
        self,
        observation: VisualDockObservation,
        omega: float,
    ) -> tuple[float, bool]:
        """Reduce only an outward turn; never steer back toward camera centre.

        The marker image position is used strictly as an FOV boundary signal.
        The returned angular velocity always keeps the requested sign (or goes
        to zero), so camera-centering can never replace marker-axis geometry.
        """

        omega = float(omega)
        if not self._turn_pushes_tag_outward(observation, omega):
            return omega, False
        margin = float(observation.fov_margin_normalized)
        if margin >= self.centerline_fov_turn_slow_normalized:
            return omega, False
        span = max(1e-6, self.centerline_fov_turn_slow_normalized - self.centerline_fov_turn_stop_normalized)
        scale = float(np.clip(
            (margin - self.centerline_fov_turn_stop_normalized) / span,
            0.0,
            1.0,
        ))
        return omega * scale, True

    def _curve_with_fov_priority(
        self,
        observation: VisualDockObservation,
        path_v: float,
        path_omega: float,
    ) -> VelocityCommand:
        """Follow the marker-axis path while enforcing an image-edge boundary.

        During CENTERLINE_DRIVE the marker may keep drifting toward an image
        edge even after in-place turning has stopped.  In that case simply
        clipping the geometric yaw to zero can still let forward translation
        carry the marker out of view.  Near the boundary we therefore add only
        the *minimum inward yaw bias* needed to keep the tag visible while the
        AMR keeps advancing toward the fixed marker-normal axis.

        This is deliberately not camera-centering: the correction is exactly
        zero away from the edge and grows only inside the FOV guard band.
        """

        omega, limited = self._limit_turn_to_keep_tag_visible(observation, path_omega)
        velocity_scale = 1.0
        margin = float(observation.fov_margin_normalized)
        bearing = float(observation.image_bearing_rad)
        edge = 0.0
        if margin < self.centerline_fov_turn_slow_normalized:
            hard_span = max(
                1e-6,
                self.centerline_fov_turn_slow_normalized - self.centerline_fov_turn_stop_normalized,
            )
            edge = float(np.clip(
                (self.centerline_fov_turn_slow_normalized - margin) / hard_span,
                0.0,
                1.0,
            ))

        # Only while actually driving and only when the tag is visibly on one
        # side of the image.  The sign is opposite the bearing, because in this
        # camera/base convention bearing*omega>0 pushes the tag farther outward.
        if (
            path_v > 1e-4
            and edge > 0.0
            and abs(bearing) > math.radians(0.25)
        ):
            if self.centerline_forward_converges(observation):
                # The frozen marker-axis intercept remains the primary target,
                # but pure straight motion can still carry the tag toward the
                # image boundary.  Near the edge add only a small *inward* yaw
                # while continuing forward.  This is visibility preservation,
                # not camera-centering: away from the FOV band the correction
                # is exactly zero, and its magnitude is capped at about 1.5 deg/s
                # by centerline_fov_drive_nudge_limit_rps.
                if self.centerline_fov_drive_nudge_limit_rps > 0.0:
                    inward_mag = self.centerline_fov_drive_nudge_limit_rps * edge
                    inward_omega = -math.copysign(inward_mag, bearing)
                    omega = inward_omega
                    # Keep translation continuous; only shave a small amount of
                    # speed at the very edge so the bounded yaw has time to act.
                    velocity_scale = min(velocity_scale, 1.0 - 0.12 * edge)
                else:
                    omega = 0.0
                    velocity_scale = 1.0
            elif self.centerline_fov_drive_nudge_limit_rps > 0.0:
                inward_mag = self.centerline_fov_drive_nudge_limit_rps * edge
                inward_omega = -math.copysign(inward_mag, bearing)
                if bearing > 0.0:
                    omega = min(omega, inward_omega)
                else:
                    omega = max(omega, inward_omega)
                # If straight motion is not reducing centreline error, use the
                # bounded inward visibility nudge as the fallback.
                velocity_scale = min(velocity_scale, 1.0 - 0.25 * edge)
        elif limited:
            velocity_scale = min(velocity_scale, 1.0 - 0.35 * edge)

        return VelocityCommand(
            path_v * velocity_scale,
            clamp(omega, -self.params.max_angular_rps, self.params.max_angular_rps),
        )

    def _begin_recovery(
        self,
        observation: VisualDockObservation,
        *,
        reverse_distance_m: float | None = None,
        reason: str = "geometry",
    ) -> VelocityCommand:
        """Create longitudinal room, then restart centreline alignment.

        Recovery is intentionally straight: it never treats DU as a docking
        alignment target.  A shorter retreat is used when the predictive FOV
        shield would otherwise park the robot at the image edge.
        """

        if not self.recovery_enabled:
            return self.abort()

        # The requested production sequence is forward-only.  Unexpected
        # automatic reverse made the live robot back away for tens of seconds
        # after a small FOV prediction error.  When reverse recovery is disabled
        # we either re-plan the initial centreline in place or fail closed if the
        # robot is already too close; never command a surprise negative v.
        if not self.autonomous_reverse_recovery_enabled:
            if reason in {"too-close", "final-gate-axis", "final-gate-before-centerline-verify"}:
                return self.abort()

            # Forward-only production docking must not abort merely because a
            # few geometry/FOV replans happened near the axis.  If the current
            # heading already crosses the frozen marker axis, latch that short
            # local intercept and keep moving toward zero instead of consuming
            # a recovery attempt.  This is the exact situation in the
            # 2026-09-07 13:28 run: ~3.3 mm lateral error, ~10 deg yaw, with the
            # zero crossing only ~2 cm ahead.
            if reason == "geometry" and self.latch_centerline_current_heading(observation):
                lateral, _yaw = self._control_pose(observation)
                self._recovery_reason = "geometry-local-forward-intercept"
                return self._centerline_straight_drive_command(observation, lateral)

            # Replanning in place is not a reverse-recovery attempt.  Do not
            # accumulate it toward recovery_max_attempts; otherwise benign FOV
            # prediction flicker can eventually terminate the docking action.
            self._success_count = 0
            self._centerline_target_m = None
            self._direct_centerline_active = False
            self._reset_alignment_holds(clear_straight_latch=True)
            self._clear_verification_pose()
            self._recovery_reason = f"{reason}-no-reverse-replan"
            self.phase = DockPhase.CENTERLINE_TURN
            return VelocityCommand(0.0, 0.0)

        if self._recovery_attempts >= self.recovery_max_attempts:
            return self.abort()

        self._recovery_attempts += 1
        retreat = (
            self.recovery_reverse_distance_m
            if reverse_distance_m is None
            else max(0.12, float(reverse_distance_m))
        )
        # 최종 접근 근처에서는 긴 recovery가 도킹을 반복시키므로
        # 정렬 공간만 짧게 만든다.
        if observation.tag_depth_m <= self.final_axis_gate_depth_m + 0.08:
            retreat = min(retreat, self.near_goal_recovery_reverse_distance_m)
        requested = max(
            self.params.staging_standoff_m + 0.25,
            observation.base_distance_m + retreat,
        )
        self._recovery_target_m = min(self.recovery_max_standoff_m, requested)
        if self._recovery_target_m <= observation.base_distance_m + 0.08:
            return self.abort()
        self._success_count = 0
        self._centerline_target_m = None
        self._reset_alignment_holds(clear_straight_latch=True)
        self._clear_verification_pose()
        self._recovery_reason = str(reason)
        self.phase = DockPhase.RECOVERY_REVERSE
        return VelocityCommand(0.0, 0.0)

    def request_visibility_recovery(
        self,
        observation: VisualDockObservation,
    ) -> VelocityCommand:
        """Escape a predictive FOV deadlock by facing the dock, then retreating.

        The outer FOV guard calls this only when it cannot execute the requested
        geometric docking command without losing the tag.  First the base turns
        in place toward marker-axis yaw=0, which normally pulls the tag away from
        the image edge without using DU as a docking objective.  Then it backs
        away at omega=0 and restarts normal centreline docking from scratch.
        """

        def inward_visibility_turn(reason: str) -> VelocityCommand:
            """Hold translation and yaw only enough to pull the tag inward.

            This is an FOV safety escape, not a docking-centre objective.  It
            intentionally leaves the geometric docking phase unchanged so the
            marker-axis controller can resume as soon as visibility recovers.
            """

            bearing = observation.image_bearing_rad
            if abs(bearing) <= math.radians(1.0):
                self._recovery_reason = reason
                return VelocityCommand(0.0, 0.0)
            self._recovery_reason = reason
            return VelocityCommand(
                0.0,
                clamp(
                    -self.visibility_acquire_turn_gain * bearing,
                    -self.visibility_acquire_turn_limit_rps,
                    self.visibility_acquire_turn_limit_rps,
                ),
            )

        # FOV is a visibility constraint, not permission to back away from a
        # good marker-axis solution.  In the normal production sequence, never
        # enter RECOVERY_REVERSE because of camera-edge prediction.  If the
        # current straight heading crosses the frozen marker axis, keep that
        # forward intercept.  Otherwise make only the minimum inward visibility
        # turn and re-plan the forward intercept from the new heading.
        if not self.autonomous_reverse_recovery_enabled:
            if self.phase == DockPhase.CENTERLINE_DRIVE:
                if self.centerline_forward_converges(observation):
                    self._recovery_reason = "fov-forward-centerline-no-reverse"
                    lateral, _yaw = self._control_pose(observation)
                    return self._centerline_straight_drive_command(observation, lateral)
                self._centerline_target_m = None
                self.phase = DockPhase.CENTERLINE_TURN
                return inward_visibility_turn("fov-centerline-replan-no-reverse")
            return inward_visibility_turn("fov-no-reverse")

        # Never ABORT just because reverse recovery has no longitudinal room.
        # The 2026-09-04 live run reached base_distance ~=1.778 m while
        # recovery_max_standoff_m was 1.55 m.  The old code entered the reverse
        # path because 1.778 < far_fov_no_reverse_distance_m (1.80), clipped
        # the target to 1.55 m, then immediately aborted because that target was
        # behind the robot.  Treat this as an FOV hold/turn case instead.
        reverse_room_m = float(self.recovery_max_standoff_m - observation.base_distance_m)
        if (
            observation.base_distance_m >= self.far_fov_no_reverse_distance_m
            or reverse_room_m < 0.12
        ):
            return inward_visibility_turn("fov-no-reverse-room")

        if self.phase in (DockPhase.RECOVERY_ALIGN, DockPhase.RECOVERY_REVERSE):
            return VelocityCommand(0.0, 0.0)
        # 태그가 가까우면 긴 FOV recovery 대신 짧은 직선 후퇴만 허용한다.
        if observation.tag_depth_m <= self.final_axis_gate_depth_m + 0.08:
            return self._begin_recovery(
                observation,
                reverse_distance_m=self.near_goal_recovery_reverse_distance_m,
                reason="near-goal-fov",
            )
        if not self.recovery_enabled or self._recovery_attempts >= self.recovery_max_attempts:
            # Exhausting optional FOV-reverse attempts is not a docking safety
            # violation.  Keep the AMR stopped in translation and preserve the
            # tag with a bounded inward turn instead of terminating the run.
            return inward_visibility_turn("fov-recovery-attempt-limit")
        self._recovery_attempts += 1
        requested = max(
            self.params.staging_standoff_m + 0.25,
            observation.base_distance_m + self.visibility_recovery_reverse_distance_m,
        )
        self._recovery_target_m = min(self.recovery_max_standoff_m, requested)
        if self._recovery_target_m <= observation.base_distance_m + 0.08:
            return inward_visibility_turn("fov-no-reverse-room")
        self._success_count = 0
        self._centerline_target_m = None
        self._reset_alignment_holds(clear_straight_latch=True)
        self._clear_verification_pose()
        self._recovery_reason = "fov-predictive-stall"
        self.phase = DockPhase.RECOVERY_ALIGN
        return VelocityCommand(0.0, 0.0)

    def _final_rc_required_forward_run_m(
        self,
        lateral_m: float,
        camera_x_m: float = 0.0,
        *,
        include_camera: bool = False,
    ) -> float:
        """Estimate forward room needed for the current precision correction.

        Rotation-centre capture may use the wider dedicated final heading cap.
        Camera centring is intentionally secondary and therefore uses the
        smaller ordinary final steering heading.  This is not a trajectory
        planner; it is a conservative trigger for the bounded back-up recovery.
        """

        axis_run = abs(float(lateral_m)) / max(
            math.tan(self.final_rc_capture_max_heading_rad),
            1e-6,
        )
        camera_run = 0.0
        if include_camera:
            camera_run = abs(float(camera_x_m)) / max(
                math.tan(self.straight_recenter_max_heading_rad),
                1e-6,
            )
        return 1.10 * max(axis_run, camera_run)

    def _begin_final_rc_space_recovery(
        self,
        observation: VisualDockObservation,
        verify_lateral: float,
        camera_x_m: float,
    ) -> VelocityCommand:
        """Stop, square yaw to zero, then back up only enough to regain room.

        This recovery is deliberately narrower than the legacy generic recovery:
        it is allowed only in the already-refreshed final precision leg.  It
        preserves the current marker-axis anchor, aligns yaw before reversing,
        backs straight, and then resumes STRAIGHT_APPROACH in rotation-centre-
        first mode.  Camera-X never steers the reverse motion.
        """

        if (
            not self.recovery_enabled
            or not self.final_rc_recovery_enabled
            or self._final_rc_recovery_attempts >= self.final_rc_recovery_max_attempts
        ):
            return self.abort()

        wall = self._wall_distance(observation)
        remaining = max(0.0, wall - self.final_base_wall_distance_m)
        include_camera = bool(
            self._final_rc_locked
            and abs(float(camera_x_m)) > self.final_camera_x_tolerance_m
        )
        required = self._final_rc_required_forward_run_m(
            verify_lateral,
            camera_x_m,
            include_camera=include_camera,
        )
        desired_room = required + self.final_rc_space_reserve_m
        retreat = max(
            self.final_rc_recovery_min_reverse_m,
            desired_room - remaining,
        )
        retreat = min(retreat, self.final_rc_recovery_max_reverse_m)

        self._final_rc_recovery_attempts += 1
        self._final_rc_recovery_active = True
        self._final_rc_recovery_target_wall_m = wall + retreat
        self._final_rc_locked = False
        self._final_rc_lock_count = 0
        self._final_space_shortage_count = 0
        self._yaw_verified = False
        self._straight_axis_latched = False
        self._precision_yaw_hold_started_at = None
        self._precision_yaw_lock_count = 0
        self._reset_straight_steering_filter()
        self._recovery_reason = "final-rc-space"
        self.phase = DockPhase.RECOVERY_ALIGN
        return VelocityCommand(0.0, 0.0)

    def _rc_precision_band(self) -> tuple[float, float, int]:
        """Return (acquire tolerance, release tolerance, stable steps).

        Before the mandatory near-field sync we intentionally use a 2 mm-class
        capture band so the robot can square itself while there is still room.
        After the sync, terminal 0.1 mm-class settings are enforced.
        """
        if self.final_axis_sync_after_yaw_enabled and not self._near_axis_refreshed:
            return (
                self.pre_near_sync_rc_tolerance_m,
                self.pre_near_sync_rc_release_m,
                self.pre_near_sync_rc_lock_stable_steps,
            )
        return (
            self.final_latched_lateral_tolerance_m,
            self.final_rc_lock_release_m,
            self.final_rc_lock_stable_steps,
        )

    def _straight_precision_command(
        self,
        observation: VisualDockObservation,
        verify_lateral: float,
        verify_yaw: float,
    ) -> VelocityCommand:
        """Final approach driven by camera-centre X and marker yaw while moving.

        In forward-coupled mode the camera optical centre / marker-centre X error
        and marker yaw are the active steering objectives.  Rotation-centre (RC)
        error stays available as an independent safety/diagnostic signal, but it
        is not chased to a sub-millimetre target and does not request a reverse
        merely to create more RC-correction room.
        """

        p = self.params
        final_depth_remaining = self._final_range_remaining(observation)
        v = min(p.max_final_linear_mps, self.distance_gain * final_depth_remaining)

        # The near-field axis rebuild is a transactional stationary measurement.
        # Once the live layer starts it, hold both translation and rotation until
        # the new axis is accepted.  This prevents verification-yaw jitter from
        # re-entering PRECISION_YAW_ALIGN mid-window.
        if self._near_axis_sync_hold_active:
            self._reset_straight_steering_filter()
            return VelocityCommand(0.0, 0.0)

        if not self._precision_axis_refreshed:
            self._reset_straight_steering_filter()
            self._final_rc_locked = False
            self._final_rc_lock_count = 0
            self._final_yaw_zero_locked = False
            return VelocityCommand(v, 0.0)

        lateral = float(verify_lateral)
        yaw = float(verify_yaw)
        camera_raw = float(observation.camera_marker_x_m)
        axis_abs = abs(lateral)

        # Before the one-time near-field axis sync, capture RC to a practical
        # 2 mm band and square yaw.  The configured terminal RC band becomes active
        # only after the fresh near-field axis has been accepted.  This separates
        # observability/registration from terminal accuracy.
        pre_near_sync = bool(
            self.final_axis_sync_after_yaw_enabled and not self._near_axis_refreshed
        )
        rc_lock_tolerance_m = (
            self.pre_near_sync_rc_tolerance_m
            if pre_near_sync
            else self.final_latched_lateral_tolerance_m
        )
        rc_release_m = (
            self.pre_near_sync_rc_release_m
            if pre_near_sync
            else self.final_rc_lock_release_m
        )
        rc_lock_steps = (
            self.pre_near_sync_rc_lock_stable_steps
            if pre_near_sync
            else self.final_rc_lock_stable_steps
        )

        # Rotation-centre lock uses stable-sample acquisition plus a small
        # release hysteresis so sub-millimetre estimator noise does not chatter the lock.
        if self.final_rc_first_enabled:
            if axis_abs <= rc_lock_tolerance_m:
                self._final_rc_lock_count += 1
                if self._final_rc_lock_count >= rc_lock_steps:
                    self._final_rc_locked = True
            elif axis_abs > rc_release_m:
                self._final_rc_lock_count = 0
                self._final_rc_locked = False
                self._final_yaw_zero_locked = False
            else:
                # Inside the hysteresis band: do not newly acquire, but do not
                # throw away an already-good lock for sub-millimetre noise.
                if not self._final_rc_locked:
                    self._final_rc_lock_count = 0
        else:
            self._final_rc_locked = True

        # A large camera residual while yaw/RC are not yet geometrically close
        # is mostly perspective, not a lateral command.  Do not let those frames
        # poison the median/EMA that will be used a moment later for precision
        # camera trim.  Start the camera filter fresh once coupled-camera
        # authority becomes physically meaningful.
        coupled_camera_geometry_ready = bool(
            self.forward_coupled_alignment_enabled
            and abs(yaw) <= self.forward_coupled_camera_zero_yaw_rad
        )
        if self.forward_coupled_alignment_enabled and not coupled_camera_geometry_ready:
            self._reset_straight_steering_filter()
            camera_filtered = float(camera_raw)
        else:
            camera_filtered = self._filtered_straight_camera_x(camera_raw)

        # ARUCO VIRTUAL DOCKING PATH
        # --------------------------
        # Do not steer from a one-point terminal prediction.  Lock one robust
        # Cubic Hermite path from the current chassis pose onto the frozen ArUco
        # marker-normal centreline, then follow that path with Pure Pursuit.
        self._predicted_final_x_m = None
        self._predictive_lock_ready = False
        if self.hermite_path_enabled and not self._dock_path_locked:
            locked = self._try_lock_docking_path(
                observation, lateral, yaw, camera_filtered
            )
            # The 5-10 frame path-quality gate is intentionally stationary.
            if not locked:
                if self._recovery_reason == "docking-path-acquisition-unstable":
                    return self.abort()
                return VelocityCommand(0.0, 0.0)

        path_cross_track, path_heading_error, path_alpha, path_lookahead, path_progress = (
            self._docking_path_tracking(
                observation, lateral, yaw, camera_filtered
            )
            if self.hermite_path_enabled
            else (0.0, -yaw, -yaw, self.pure_pursuit_lookahead_mid_m, 0.0)
        )
        if self._dock_path_status in {"VALIDATION_DIVERGED", "VALIDATION_NO_IMPROVEMENT"}:
            if self._dock_path_reacquire_count < self.hermite_path_max_reacquire:
                self._dock_path_reacquire_count += 1
                self._reset_docking_path(clear_reacquire=False)
                self._dock_path_status = f"REACQUIRE {self._dock_path_reacquire_count}/{self.hermite_path_max_reacquire}"
                self._reset_straight_steering_filter()
                return VelocityCommand(0.0, 0.0)
            self._recovery_reason = "docking-path-validation-failed"
            return self.abort()

        # ENTRY GATE is a deadline.  Hermite is designed to merge onto the
        # straight marker-normal line *outside* the gate.  At the gate, only a
        # verified straight lock is allowed; no last-moment rotation in a narrow
        # chassis-width lane.
        wall_distance_now = self._wall_distance(observation)
        entry_gate_reached = bool(
            self.straight_only_entry_gate_enabled
            and wall_distance_now <= self.straight_only_entry_wall_distance_m
        )
        pre_entry_align_active = bool(
            self.straight_only_entry_gate_enabled
            and not self._straight_only_locked
            and wall_distance_now <= self.straight_only_entry_wall_distance_m + self.straight_only_pre_entry_align_buffer_m
        )
        path_entry_ok = bool(
            self._dock_path_locked
            and (self._dock_path_validation_passed or path_progress < self.hermite_path_validation_run_m)
            and abs(path_cross_track) <= self.path_lock_cross_track_m
            and abs(path_heading_error) <= self.path_lock_heading_rad
            and abs(camera_filtered) <= self.final_camera_x_tolerance_m
            and abs(yaw) <= self.final_latched_yaw_tolerance_rad
            and axis_abs <= self.straight_only_abort_lateral_m
        )
        self._predictive_lock_ready = bool(path_entry_ok)  # backward UI name

        if self.straight_only_final_enabled and self.straight_only_entry_gate_enabled:
            if not self._straight_only_locked:
                if pre_entry_align_active and path_entry_ok:
                    self._straight_only_abort_count = 0
                    self._straight_only_entry_count += 1
                else:
                    self._straight_only_entry_count = 0
                if self._straight_only_entry_count >= self.straight_only_entry_stable_steps:
                    self._straight_only_locked = True
                    self._straight_only_entry_count = 0
                    self._straight_only_abort_count = 0
                    self._straight_axis_latched = True
                    self._straight_latched_lateral_m = lateral
                    self._straight_latched_yaw_rad = yaw
                    self._dock_path_status = "STRAIGHT_LOCKED"
                    self._reset_straight_steering_filter()
                elif entry_gate_reached:
                    self._straight_only_abort_count += 1
                    if self._straight_only_abort_count >= self.straight_only_abort_steps:
                        self._recovery_reason = "entry-gate-path-alignment-not-ready"
                        return self.abort()
                    return VelocityCommand(0.0, 0.0)

            if self._straight_only_locked:
                straight_only_violation = bool(
                    axis_abs > self.straight_only_abort_lateral_m
                    or abs(camera_filtered) > self.straight_only_abort_camera_x_m
                    or abs(yaw) > self.straight_only_abort_yaw_rad
                )
                if straight_only_violation:
                    self._straight_only_abort_count += 1
                else:
                    self._straight_only_abort_count = 0
                if self._straight_only_abort_count >= self.straight_only_abort_steps:
                    self._recovery_reason = "straight-only-lane-drift"
                    return self.abort()
                if final_depth_remaining > 0.35:
                    range_speed_cap = self.forward_coupled_max_linear_mps
                elif final_depth_remaining > 0.15:
                    range_speed_cap = min(self.forward_coupled_max_linear_mps, 0.055)
                elif final_depth_remaining > 0.06:
                    range_speed_cap = min(self.forward_coupled_max_linear_mps, 0.035)
                else:
                    range_speed_cap = min(self.forward_coupled_max_linear_mps, 0.018)
                v = min(v, range_speed_cap)
                return VelocityCommand(max(0.0, v), 0.0)

        # Estimate whether the remaining longitudinal room can physically remove
        # the outstanding residual with the allowed final heading.  Persist for
        # several frames so one noisy sample cannot cause an unexpected reverse.
        needs_axis = axis_abs > rc_lock_tolerance_m
        coupled_camera_ready = bool(
            self.forward_coupled_alignment_enabled
            and abs(yaw) <= self.forward_coupled_camera_zero_yaw_rad
        )
        camera_phase_ready = bool(
            coupled_camera_ready
            or (
                self._final_rc_locked
                and self._final_yaw_zero_locked
                and (self._near_axis_refreshed or not self.final_axis_sync_after_yaw_enabled)
            )
        )
        needs_camera = bool(
            (not self.axis_yaw_straight_final_enabled)
            and camera_phase_ready
            and abs(camera_filtered) > self.final_camera_x_tolerance_m
        )
        if self.forward_coupled_alignment_enabled:
            # Camera-X + yaw are the final forward-control objectives.  RC is a
            # safety/diagnostic cross-check only, so do not reverse just because
            # RC is not at a sub-millimetre target.  Large persistent geometry
            # disagreement is still handled by the normal drift/safety gates.
            needs_axis = False
            needs_camera = False
        if needs_axis or needs_camera:
            required_run = self._final_rc_required_forward_run_m(
                lateral,
                camera_filtered,
                include_camera=needs_camera and not needs_axis,
            )
            room_short = final_depth_remaining < required_run + self.final_rc_space_reserve_m
            if room_short:
                self._final_space_shortage_count += 1
            else:
                self._final_space_shortage_count = 0
            if (
                room_short
                and self._final_space_shortage_count >= self.final_rc_space_trigger_steps
            ):
                return self._begin_final_rc_space_recovery(
                    observation,
                    lateral,
                    camera_filtered,
                )
        else:
            self._final_space_shortage_count = 0

        omega = 0.0
        if self.straight_recenter_enabled:
            if self.forward_coupled_alignment_enabled:
                # ARUCO PATH TRACKING — CUBIC HERMITE + PURE PURSUIT
                # -----------------------------------------------------
                # The frozen path already encodes the desired lateral motion and
                # final tangent.  Pure Pursuit looks ahead on that path; heading
                # feedback damps residual chassis angle without independently
                # chasing camera-X and yaw in opposite directions.
                if final_depth_remaining > 0.35:
                    range_speed_cap = self.forward_coupled_max_linear_mps
                elif final_depth_remaining > 0.15:
                    range_speed_cap = min(self.forward_coupled_max_linear_mps, 0.055)
                elif final_depth_remaining > 0.06:
                    range_speed_cap = min(self.forward_coupled_max_linear_mps, 0.035)
                else:
                    range_speed_cap = min(self.forward_coupled_max_linear_mps, 0.018)
                v = min(v, range_speed_cap)

                # Slow for meaningful tracking error, but keep moving like a
                # path follower instead of stop-turn-stop oscillation.  Only a
                # truly large heading error pauses translation.
                path_ct_abs = abs(float(path_cross_track))
                path_hd_abs = abs(float(path_heading_error))
                if path_ct_abs > 0.050 or path_hd_abs > math.radians(3.0):
                    v = min(v, 0.022)
                elif path_ct_abs > 0.025 or path_hd_abs > math.radians(1.5):
                    v = min(v, 0.038)
                elif path_ct_abs > 0.012 or path_hd_abs > math.radians(0.8):
                    v = min(v, 0.055)
                # A valid Hermite merge may deliberately ask for several
                # degrees of temporary heading.  Do not stop merely because
                # target path heading and chassis heading differ by 5 deg; that
                # can deadlock before any translational convergence is possible.
                # Stop only for a very large look-ahead steering error.
                if abs(float(path_alpha)) >= math.radians(12.0):
                    v = 0.0
                elif abs(yaw) >= math.radians(15.0):
                    v = min(v, 0.012)

                lookahead = max(0.10, float(path_lookahead))
                curvature = 2.0 * math.sin(float(path_alpha)) / lookahead
                omega_pp = float(v) * curvature
                omega_target = omega_pp + self.pure_pursuit_heading_gain * float(path_heading_error)
                omega_target = clamp(
                    omega_target,
                    -self.pure_pursuit_omega_limit_rps,
                    self.pure_pursuit_omega_limit_rps,
                )
                omega = self._slew_limit_straight_omega(
                    omega_target,
                    observation.tag_depth_m,
                    cap_override_rps=self.pure_pursuit_omega_limit_rps,
                )

                # With a hard gate, leave enough time for convergence outside
                # the narrow lane.  The curve endpoint itself is already placed
                # outside the user gate by hermite_path_merge_margin_m.
                if pre_entry_align_active and not entry_gate_reached and not path_entry_ok:
                    v = min(v, 0.030)

            # PHASE A — RC CAPTURE. Camera-X is measured/displayed but has zero
            # steering authority until the physical rotation centre is inside the configured precision band.
            elif self.final_rc_first_enabled and not self._final_rc_locked:
                # Use a shorter dedicated lookahead for RC capture so the
                # physical centreline is reached early, while ample forward
                # room is still available for yaw-zero and camera/axis sync.
                lookahead = max(
                    0.035,
                    min(self.final_rc_capture_lookahead_m, max(final_depth_remaining, 0.035)),
                )
                axis_heading = math.atan2(lateral, lookahead)
                axis_heading = float(np.clip(
                    axis_heading,
                    -self.final_rc_capture_max_heading_rad,
                    self.final_rc_capture_max_heading_rad,
                ))
                heading_error = wrap_angle(axis_heading - yaw)
                if (
                    axis_abs <= rc_lock_tolerance_m
                    and abs(yaw) <= self.straight_recenter_yaw_deadband_rad
                ):
                    heading_error = 0.0
                omega_target = clamp(
                    self.straight_recenter_heading_gain * heading_error,
                    -self.final_rc_capture_omega_limit_rps,
                    self.final_rc_capture_omega_limit_rps,
                )
                omega = self._slew_limit_straight_omega(
                    omega_target,
                    observation.tag_depth_m,
                    cap_override_rps=self.final_rc_capture_omega_limit_rps,
                )
                # Do not burn the whole remaining range while the RC is still
                # outside the requested band.
                v = min(v, self.final_rc_capture_max_linear_mps)
                if axis_abs > self.straight_precision_slow_error_m:
                    v *= max(self.straight_precision_min_speed_scale, 0.35)

            # v34 AXIS->YAW->STRAIGHT: once RC is captured, stop here and let
            # the outer phase transition perform exact in-place yaw alignment.
            # Camera-X is diagnostic only and never receives steering authority.
            elif self.axis_yaw_straight_final_enabled:
                v = 0.0
                omega = 0.0

            # PHASE B — DUAL PRECISION (legacy/coupled modes only). Keep the
            # physical axis dominant; camera-X is only a secondary trim.
            else:
                lateral_for_recenter = lateral
                if abs(lateral_for_recenter) <= self.straight_recenter_deadband_m:
                    lateral_for_recenter = 0.0
                lookahead = max(self.straight_recenter_lookahead_m, final_depth_remaining)
                axis_heading = math.atan2(lateral_for_recenter, lookahead)

                # Camera steering is deliberately withheld until RC has been
                # captured, the chassis has been squared to yaw~=0, and the
                # fresh near-field camera/axis sync refresh (when enabled) has
                # completed.  This prevents a yaw-induced camera residual from
                # being mistaken for a lateral error and consuming the final
                # forward room.
                camera_x_m = camera_filtered if camera_phase_ready else 0.0
                if abs(camera_x_m) <= self.straight_camera_x_deadband_m:
                    camera_x_m = 0.0
                camera_heading = -math.atan2(camera_x_m, lookahead)

                desired_heading = (
                    self.straight_axis_trim_gain * axis_heading
                    + self.straight_camera_x_trim_gain * camera_heading
                )
                desired_heading = float(np.clip(
                    desired_heading,
                    -self.straight_recenter_max_heading_rad,
                    self.straight_recenter_max_heading_rad,
                ))
                heading_error = wrap_angle(desired_heading - yaw)
                if (
                    lateral_for_recenter == 0.0
                    and camera_x_m == 0.0
                    and abs(yaw) <= self.straight_recenter_yaw_deadband_rad
                ):
                    heading_error = 0.0
                omega_target = clamp(
                    self.straight_recenter_heading_gain * heading_error,
                    -self.straight_recenter_omega_limit_rps,
                    self.straight_recenter_omega_limit_rps,
                )
                omega = self._slew_limit_straight_omega(
                    omega_target,
                    observation.tag_depth_m,
                )

                if observation.tag_depth_m <= self.final_axis_gate_depth_m:
                    worst_metric_error = max(axis_abs, abs(camera_filtered))
                    gate = max(
                        self.final_latched_lateral_tolerance_m,
                        self.final_camera_x_tolerance_m,
                    )
                    span = max(1e-6, self.straight_precision_slow_error_m - gate)
                    excess = float(np.clip((worst_metric_error - gate) / span, 0.0, 1.0))
                    speed_scale = 1.0 - (
                        1.0 - self.straight_precision_min_speed_scale
                    ) * excess
                    v *= speed_scale

                    # Sub-millimetre terminal convergence needs more time per
                    # lateral correction than the former 2 mm gate.  Reduce
                    # translation progressively as the *robust* RC/camera
                    # residual enters the last few millimetres instead of
                    # driving through the zero crossing at 20 mm/s.
                    precision_error = max(axis_abs, abs(camera_filtered))
                    if precision_error <= 0.003:
                        v = min(v, 0.012)
                    if precision_error <= 0.001:
                        v = min(v, 0.007)
                    if precision_error <= 0.00030:
                        v = min(v, 0.004)

        return VelocityCommand(v, omega)

    def command(self, observation: VisualDockObservation) -> VelocityCommand:
        if self.phase in (DockPhase.DOCKED, DockPhase.ABORTED):
            return VelocityCommand(0.0, 0.0)
        # A near-axis sync is a transactional stationary measurement owned by
        # the live layer.  Freeze the controller state itself -- not only the
        # outgoing command -- so noisy yaw/vision frames cannot bounce phases
        # or invalidate the sampling window while the robot is intentionally
        # stopped.
        if self._near_axis_sync_hold_active:
            return VelocityCommand(0.0, 0.0)
        if not observation.visible:
            self._success_count = 0
            return VelocityCommand(0.0, 0.0)

        p = self.params
        remaining = observation.remaining_m
        du_error = observation.du_error_px
        bearing_error = observation.bearing_error_rad

        # A usable axis pose means we already know the marker-centre NORMAL
        # axis relative to the AMR rotation centre.  Once this has been locked,
        # a brief per-frame angle-reliability drop can be bridged by the EKF.
        axis_pose_available = bool(
            observation.fused_lateral_m is not None
            and observation.fused_yaw_rad is not None
        )
        axis_pose_usable = bool(
            (axis_pose_available and (observation.angle_reliable or self._angle_was_reliable))
            or (not self.require_marker_axis_pose and observation.angle_reliable)
        )

        if self.phase in (DockPhase.RECOVERY_ALIGN, DockPhase.RECOVERY_REVERSE) and not axis_pose_usable:
            return self.abort()

        if not axis_pose_usable:
            self._angle_was_reliable = False
            self._success_count = 0
            self._centerline_target_m = None
            self._direct_centerline_active = False
            self._reset_alignment_holds(clear_straight_latch=True)
            self._clear_verification_pose()
            self.phase = DockPhase.VISION_APPROACH

            coarse_axis_available = bool(
                self.coarse_axis_start_enabled
                and observation.coarse_lateral_m is not None
                and observation.coarse_yaw_rad is not None
            )
            if coarse_axis_available:
                # Start by pointing toward the marker NORMAL centreline as soon
                # as coarse PnP is available.  Translation stays stopped during
                # this turn.  The coarse pose is never used for the final 2 mm
                # lock; precise PnP/EKF takes over as soon as it is available.
                coarse_lateral = float(observation.coarse_lateral_m)
                coarse_yaw = wrap_angle(float(observation.coarse_yaw_rad))
                desired = self._startup_centerline_heading(observation, coarse_lateral)
                heading_error = wrap_angle(desired - coarse_yaw)
                if abs(heading_error) > self.coarse_axis_heading_tolerance_rad:
                    return VelocityCommand(
                        0.0,
                        clamp(
                            self.coarse_axis_turn_gain * heading_error,
                            -self.coarse_axis_turn_limit_rps,
                            self.coarse_axis_turn_limit_rps,
                        ),
                    )
                # Keep following the SAME centreline intercept from startup.
                # A small heading hold is allowed while the marker grows; when
                # precise PnP locks, the target is carried across unchanged.
                if observation.base_distance_m <= self.angle_required_base_distance_m:
                    return VelocityCommand(0.0, 0.0)
                approach_remaining = max(
                    0.0, observation.base_distance_m - self.angle_required_base_distance_m
                )
                v = min(p.max_linear_mps, self.distance_gain * approach_remaining)
                v *= max(0.25, math.cos(heading_error))
                omega = clamp(
                    self.centerline_heading_gain * heading_error,
                    -min(self.coarse_axis_turn_limit_rps, self.centerline_heading_limit_rps),
                    min(self.coarse_axis_turn_limit_rps, self.centerline_heading_limit_rps),
                )
                return VelocityCommand(v, omega)

            # If even coarse marker-normal geometry is not usable yet, DU may
            # only be used as a visibility-acquisition signal.  Previously a
            # tag beyond 25 deg simply produced v=0,w=0 forever.  Now the base
            # gently turns in place to keep/reacquire the tag, then coarse/
            # precise marker-axis control takes over.
            if self.require_marker_axis_pose:
                if abs(bearing_error) > math.radians(25.0):
                    return VelocityCommand(
                        0.0,
                        clamp(
                            -self.visibility_acquire_turn_gain * bearing_error,
                            -self.visibility_acquire_turn_limit_rps,
                            self.visibility_acquire_turn_limit_rps,
                        ),
                    )
                if observation.base_distance_m <= self.angle_required_base_distance_m:
                    return VelocityCommand(0.0, 0.0)
                approach_remaining = max(
                    0.0,
                    observation.base_distance_m - self.angle_required_base_distance_m,
                )
                v = min(p.max_linear_mps, self.distance_gain * approach_remaining)
                v *= max(0.20, math.cos(bearing_error))
                omega = 0.0
                if self.allow_du_steering_before_axis_lock:
                    if abs(du_error) <= self.command_deadband_px:
                        bearing_error = 0.0
                    omega = clamp(
                        -self.du_bearing_gain * bearing_error,
                        -p.max_angular_rps,
                        p.max_angular_rps,
                    )
                return VelocityCommand(v, omega)

            # Legacy simulation/fallback mode only.
            if observation.base_distance_m <= self.angle_required_base_distance_m:
                return VelocityCommand(0.0, 0.0)
            if abs(du_error) <= self.command_deadband_px:
                bearing_error = 0.0
            approach_remaining = max(
                0.0, observation.base_distance_m - self.angle_required_base_distance_m
            )
            v = min(p.max_linear_mps, self.distance_gain * approach_remaining)
            if abs(bearing_error) > math.radians(25.0):
                v = 0.0
            else:
                v *= max(0.2, math.cos(bearing_error))
            omega = clamp(
                -self.du_bearing_gain * bearing_error,
                -p.max_angular_rps,
                p.max_angular_rps,
            )
            return VelocityCommand(v, omega)

        # From here on, y/yaw come from the marker physical centre axis and the
        # AMR rotation centre. DU does not define that physical axis; only the
        # final precision leg may use its offset-corrected residual as a small
        # secondary trim toward zero.
        lateral, yaw = self._control_pose(observation)
        verify_lateral, verify_yaw = self._update_verification_pose(lateral, yaw)
        if not self._angle_was_reliable:
            # Precise PnP takes over without throwing away the intercept that was
            # already selected from coarse camera geometry at startup.  This is
            # what removes the visible distance-triggered heading change.
            self.phase = DockPhase.CENTERLINE_TURN
        self._angle_was_reliable = True

        stopped = abs(observation.v) <= 0.025 and abs(observation.omega) <= 0.06
        wall_distance_m = self._wall_distance(observation)
        at_final_depth = bool(
            self.final_base_wall_distance_m - self.final_base_wall_tolerance_m
            <= wall_distance_m
            <= self.final_base_wall_distance_m + self.final_base_wall_tolerance_m
        )
        camera_marker_x_m = observation.camera_marker_x_m
        camera_gate_m = (
            float(self._straight_camera_x_filtered_m)
            if self._straight_camera_x_filtered_m is not None
            and math.isfinite(float(self._straight_camera_x_filtered_m))
            else float(camera_marker_x_m)
        )
        strict_final_aligned = (
            abs(lateral) <= self.final_latched_lateral_tolerance_m
            and abs(verify_lateral) <= self.final_latched_lateral_tolerance_m
            and abs(camera_gate_m) <= self.final_camera_x_tolerance_m
            and abs(yaw) <= self.final_latched_yaw_tolerance_rad
            and abs(verify_yaw) <= self.final_latched_yaw_tolerance_rad
        )
        # v5: entering FINAL_HOLD itself is strict.  The AMR rotation centre must
        # already be within 2 mm of the latest marker centre axis *and* the
        # marker centre must be within 2 mm of the camera optical centre in X.
        # The LIVE loop repeats the same gates while stationary before success.
        if (
            at_final_depth
            and strict_final_aligned
            and (self._straight_axis_latched or self.forward_coupled_alignment_enabled)
        ):
            self._straight_axis_latched = True
            self._final_yaw_zero_locked = True
            self.phase = DockPhase.FINAL_HOLD
            return VelocityCommand(0.0, 0.0)
        self._success_count = 0
        if self.phase == DockPhase.FINAL_HOLD:
            # FINAL_HOLD must remain inside the *current* final alignment gates,
            # not merely the values captured when the hold was entered.  This
            # prevents a robot that has settled at ~0.6 deg yaw from being
            # reported DOCKED just because it entered the hold near 0 deg.
            if strict_final_aligned:
                self._final_hold_alignment_violation_started_at = None
            else:
                self._final_hold_alignment_violation_started_at = (
                    self._final_hold_alignment_violation_started_at or time.monotonic()
                )
                if (
                    time.monotonic() - self._final_hold_alignment_violation_started_at
                    >= max(0.35, self.straight_drift_hold_s)
                ):
                    self._final_hold_alignment_violation_started_at = None
                    if self.straight_only_final_enabled and self._straight_only_locked:
                        self._recovery_reason = "straight-only-final-alignment-drift"
                        return self.abort()
                    self.phase = DockPhase.STRAIGHT_APPROACH
                    return VelocityCommand(0.0, 0.0)

            # Final depth is a stop-only verification zone. A single noisy
            # lateral/yaw sample must never trigger a twitching correction.
            # Only a large *persistent* robust drift exits the hold.
            severe_final_drift = bool(
                abs(verify_lateral) > self.straight_drift_lateral_stop_m
                or abs(verify_yaw) > self.straight_drift_yaw_stop_rad
            )
            if severe_final_drift:
                self._straight_drift_started_at = self._straight_drift_started_at or time.monotonic()
                if time.monotonic() - self._straight_drift_started_at >= self.straight_drift_hold_s:
                    self._straight_axis_latched = False
                    self._yaw_verified = False
                    self._centerline_hold_started_at = None
                    self._yaw_hold_started_at = None
                    if abs(verify_lateral) > self.straight_drift_lateral_stop_m:
                        self._centerline_verified = False
                        self.phase = DockPhase.CENTERLINE_TURN
                        self._centerline_target_m = None
                    else:
                        self.phase = DockPhase.YAW_ALIGN
                    self._straight_drift_started_at = None
            else:
                self._straight_drift_started_at = None
            return VelocityCommand(0.0, 0.0)

        if self.phase == DockPhase.RECOVERY_ALIGN:
            # Reverse is a last resort.  First square the *current fused yaw*
            # (not the lagging verification median), then recompute both the
            # camera residual and the forward room.  If yaw-zero makes the
            # geometry feasible again, cancel recovery and continue forward.
            if self._final_rc_recovery_active:
                if abs(observation.v) > 0.005:
                    return VelocityCommand(0.0, 0.0)
                recovery_yaw = float(yaw)
                if (
                    abs(recovery_yaw) <= self.final_rc_recovery_yaw_tolerance_rad
                    and abs(observation.omega) <= 0.02
                ):
                    camera_now = self._filtered_straight_camera_x(
                        float(observation.camera_marker_x_m)
                    )
                    axis_now = float(verify_lateral)
                    remaining_now = self._final_range_remaining(observation)
                    axis_ok = abs(axis_now) <= self.final_latched_lateral_tolerance_m
                    camera_ok = abs(camera_now) <= self.final_camera_x_tolerance_m
                    required_now = self._final_rc_required_forward_run_m(
                        axis_now,
                        camera_now,
                        include_camera=axis_ok and not camera_ok,
                    )
                    room_ok = remaining_now >= required_now + self.final_rc_space_reserve_m
                    if (axis_ok and camera_ok) or room_ok:
                        # The field run showed this exact case: camera-X looked
                        # bad only because yaw was still ~1 deg.  Once squared,
                        # keep the fresh axis and spend the remaining forward
                        # distance instead of backing away.
                        self._final_rc_recovery_active = False
                        self._final_rc_recovery_target_wall_m = None
                        self._final_space_shortage_count = 0
                        self._final_yaw_zero_locked = True
                        self._yaw_verified = True
                        if axis_ok:
                            self._final_rc_locked = True
                            self._final_rc_lock_count = self.final_rc_lock_stable_steps
                        self.phase = DockPhase.STRAIGHT_APPROACH
                        return VelocityCommand(0.0, 0.0)

                    self.phase = DockPhase.RECOVERY_REVERSE
                    return VelocityCommand(0.0, 0.0)
                omega_mag = min(
                    self.precision_yaw_speed_rps,
                    max(math.radians(0.12), 0.85 * abs(recovery_yaw)),
                )
                return VelocityCommand(
                    0.0,
                    -math.copysign(omega_mag, recovery_yaw),
                )

            # Visibility recovery is deliberately marker-axis based, not
            # camera-centre based. Turning toward yaw=0 leaves the robot in a
            # clean heading for the following straight reverse.
            if abs(observation.v) > 0.005:
                return VelocityCommand(0.0, 0.0)
            if abs(yaw) <= math.radians(2.0) and abs(observation.omega) <= 0.03:
                self.phase = DockPhase.RECOVERY_REVERSE
                return VelocityCommand(0.0, 0.0)
            return VelocityCommand(
                0.0,
                clamp(
                    -self.yaw_align_gain * yaw,
                    -p.max_angular_rps,
                    p.max_angular_rps,
                ),
            )

        # Once straight recovery has started, finish it before evaluating the
        # usual too-close trigger again. Otherwise every recovery frame would
        # start a new attempt instead of actually backing away.
        if self.phase == DockPhase.RECOVERY_REVERSE:
            if self._final_rc_recovery_active:
                target_wall = self._final_rc_recovery_target_wall_m
                if target_wall is None:
                    return self.abort()
                remaining_reverse = float(target_wall) - wall_distance_m
                if remaining_reverse <= p.intercept_tolerance_m:
                    # Stop after creating room. Keep the refreshed marker axis,
                    # but force a fresh RC capture before camera-X gets steering
                    # authority again.
                    self._final_rc_recovery_active = False
                    self._final_rc_recovery_target_wall_m = None
                    self._final_rc_locked = False
                    self._final_rc_lock_count = 0
                    self._final_yaw_zero_locked = False
                    self._final_space_shortage_count = 0
                    self._yaw_verified = False
                    self._straight_axis_latched = False
                    self._clear_verification_pose()
                    self._reset_straight_steering_filter()
                    self.phase = DockPhase.STRAIGHT_APPROACH
                    return VelocityCommand(0.0, 0.0)

                braking_remaining = max(
                    0.0, remaining_reverse - p.intercept_tolerance_m
                )
                braking_cap = math.sqrt(
                    max(0.0, 2.0 * p.max_linear_accel_mps2 * braking_remaining)
                )
                v_mag = min(self.final_rc_recovery_speed_mps, braking_cap)
                return VelocityCommand(-v_mag, 0.0)

            remaining_reverse = self._recovery_target_m - observation.base_distance_m
            if remaining_reverse <= p.intercept_tolerance_m:
                # Recovery is only for creating room. Stop first, then restart
                # the normal camera-axis docking sequence from CENTERLINE_TURN.
                self.phase = DockPhase.CENTERLINE_TURN
                self._centerline_target_m = None
                return VelocityCommand(0.0, 0.0)

            # Fast STRAIGHT recovery. Do not steer with DU, marker-axis error,
            # yaw, or FOV while backing away. The robot keeps its current
            # heading (omega=0), creates longitudinal room quickly, then the
            # ordinary centreline -> yaw-zero -> straight docking sequence
            # starts again from scratch.
            braking_remaining = max(0.0, remaining_reverse - p.intercept_tolerance_m)
            braking_cap = math.sqrt(max(0.0, 2.0 * p.max_linear_accel_mps2 * braking_remaining))
            v_mag = min(self.recovery_reverse_speed_mps, braking_cap)
            return VelocityCommand(-v_mag, 0.0)

        # The per-AMR RC-to-wall setting is also a hard physical approach
        # boundary.  If the measured wall distance has already crossed below
        # target-tolerance, stop fail-closed before any alignment/recovery logic
        # can issue another forward command.
        if (
            self._coarse_yaw_verified
            and wall_distance_m < self.final_base_wall_distance_m - self.final_base_wall_tolerance_m
        ):
            # If the robot has consumed the forward room before both precision gates
            # are satisfied, do not keep steering in place or abort immediately.
            # Square yaw, create bounded reverse room, then recapture RC first.
            if (
                self._precision_axis_refreshed
                and not strict_final_aligned
                and self.final_rc_recovery_enabled
            ):
                return self._begin_final_rc_space_recovery(
                    observation,
                    verify_lateral,
                    camera_marker_x_m,
                )
            return self.abort()

        # Final longitudinal gate is AMR-specific and measured from the rotation
        # centre to the wall.  Camera depth is still used for vision/FOV, but it
        # must not stop the robot early when camera mounting offsets differ.
        if wall_distance_m <= self.final_base_wall_distance_m + self.final_base_wall_tolerance_m:
            # After centreline + yaw have each been verified for three seconds,
            # the last leg is intentionally straight-only. At the depth gate we
            # stop first and evaluate robust geometry while stationary instead
            # of reacting to one noisy camera frame.
            if self._straight_axis_latched:
                if strict_final_aligned:
                    self.phase = DockPhase.FINAL_HOLD
                    return VelocityCommand(0.0, 0.0)
                # If either precision gate is still open, keep the already-verified
                # straight latch and use the remaining depth margin for the
                # bounded precision recenter.  Do not drop back into YAW_ALIGN
                # merely because camera-X is still a few millimetres off.
                self.phase = DockPhase.STRAIGHT_APPROACH
                return self._straight_precision_command(
                    observation, verify_lateral, verify_yaw
                )
            if not self._centerline_verified:
                # Even at the final depth gate, never bypass FIX9's settled
                # centreline verification.  A lagging sub-mm median is not
                # permission to yaw if the current/raw base-centre error is
                # still several millimetres.
                if self.phase == DockPhase.CENTERLINE_HOLD:
                    stationary = bool(
                        abs(observation.v) <= self.yaw_hold_stationary_linear_mps
                        and abs(observation.omega) <= self.yaw_hold_stationary_angular_rps
                    )
                    raw_ok = abs(lateral) <= self.centerline_lock_tolerance_m
                    robust_ok = abs(verify_lateral) <= self.centerline_lock_tolerance_m
                    if stationary and raw_ok and robust_ok:
                        hold_now = time.monotonic()
                        self._centerline_hold_started_at = self._centerline_hold_started_at or hold_now
                        self._centerline_lock_count += 1
                        if (
                            self._centerline_lock_count >= self.centerline_lock_stable_steps
                            and hold_now - self._centerline_hold_started_at >= self.centerline_hold_s
                        ):
                            self._centerline_verified = True
                            self._yaw_verified = False
                            self.phase = DockPhase.YAW_ALIGN
                            self._centerline_target_m = None
                            self._centerline_hold_started_at = None
                            self._centerline_lock_count = 0
                            self._yaw_centerline_guard_count = 0
                            self._verification_yaw_history.clear()
                            self._verification_yaw_history.append(float(yaw))
                            self._verification_yaw_rad = float(yaw)
                        return VelocityCommand(0.0, 0.0)
                    if not stationary:
                        self._centerline_hold_started_at = None
                        self._centerline_lock_count = 0
                        return VelocityCommand(0.0, 0.0)
                    return self._begin_recovery(
                        observation,
                        reverse_distance_m=self.near_goal_recovery_reverse_distance_m,
                        reason="final-gate-before-centerline-verify",
                    )
                if (
                    abs(lateral) <= self.centerline_lock_tolerance_m
                    and abs(verify_lateral) <= self.centerline_lock_tolerance_m
                ):
                    self.phase = DockPhase.CENTERLINE_HOLD
                    self._centerline_hold_started_at = None
                    self._centerline_lock_count = 0
                    self._verification_lateral_history.clear()
                    self._verification_yaw_history.clear()
                    self._verification_lateral_history.append(float(lateral))
                    self._verification_yaw_history.append(float(yaw))
                    self._verification_lateral_m = float(lateral)
                    self._verification_yaw_rad = float(yaw)
                    return VelocityCommand(0.0, 0.0)
                return self._begin_recovery(
                    observation,
                    reverse_distance_m=self.near_goal_recovery_reverse_distance_m,
                    reason="final-gate-before-centerline-verify",
                )
            # Once the coarse face-marker yaw is complete, never jump back to
            # the initial alignment sequence at the final-depth gate.  The fresh
            # post-yaw geometry and camera-X residual are the final-leg truth.
            if self._coarse_yaw_verified:
                if self.require_post_yaw_axis_refresh and not self._precision_axis_refreshed:
                    self.phase = DockPhase.POST_YAW_AXIS_REFRESH
                    return VelocityCommand(0.0, 0.0)
                self.phase = DockPhase.STRAIGHT_APPROACH
                return self._straight_precision_command(observation, verify_lateral, verify_yaw)

            # We are genuinely still in the pre-refresh coarse-yaw portion.
            if abs(verify_lateral) <= self.centerline_recenter_tolerance_m:
                self.phase = DockPhase.YAW_ALIGN
                self._yaw_verified = False
                return VelocityCommand(0.0, 0.0)
            return VelocityCommand(0.0, 0.0)

        # Once coarse yaw is verified, the AMR-specific rotation-centre-to-wall
        # target is the longitudinal hard limit.  Do not infer this limit from
        # camera depth or camera-forward geometry.
        if self._coarse_yaw_verified:
            too_close_base_threshold_m = (
                self.final_base_wall_distance_m - self.final_base_wall_tolerance_m
            )
            too_close_distance_m = wall_distance_m
        else:
            too_close_base_threshold_m = self.params.goal_standoff_m - 0.03
            too_close_distance_m = observation.base_distance_m

        if too_close_distance_m < too_close_base_threshold_m:
            # A single raw/fused base-distance excursion must not immediately
            # abort the real robot when the camera still shows meaningful
            # forward room.  This exact disagreement occurred in the 2026-09-09
            # field run: base distance crossed the 0.90 m too-close threshold
            # while tag depth was still about 0.56 m.  Stop in place and request
            # one fresh post-yaw world-axis rebuild; if the disagreement remains
            # after that bounded revalidation, the next pass falls back to the
            # existing fail-closed too-close abort.
            camera_still_far = (
                observation.tag_depth_m
                > self.final_tag_depth_m
                + self.final_tag_depth_tolerance_m
                + self.too_close_camera_margin_m
            )
            can_revalidate = (
                self.too_close_revalidate_enabled
                and self._coarse_yaw_verified
                and self._precision_axis_refreshed
                and camera_still_far
                and self._too_close_revalidate_count < self.too_close_revalidate_max_attempts
            )
            if can_revalidate:
                self._too_close_revalidate_count += 1
                self._precision_axis_refreshed = not self.require_post_yaw_axis_refresh
                self._clear_verification_pose()
                self._straight_drift_started_at = None
                self._recovery_reason = "too-close-camera-disagreement-revalidate"
                self.phase = DockPhase.POST_YAW_AXIS_REFRESH
                return VelocityCommand(0.0, 0.0)
            return self._begin_recovery(observation, reason="too-close")

        # Do not reverse merely because the visible marker is near an image
        # edge.  FOV is now a yaw boundary: rotate only as far as visibility
        # permits, then translate toward the fixed marker-normal axis.  The
        # ordinary intercept planner below still requests recovery if the
        # geometry itself is genuinely infeasible.

        # PHASE 1: centreline alignment using the frozen initial marker axis.
        # A sub-millimetre *median* alone is not enough to start yaw: the
        # 2026-09-07 run had verification=0.987 mm while the current fused
        # axis error shown on the fresh frame was about 3.4 mm.  Require both
        # current/raw and robust values to be <= 1 mm, then stop and verify the
        # settled base for a short stationary window before yaw alignment.
        if self.phase in (DockPhase.VISION_APPROACH, DockPhase.CENTERLINE_TURN, DockPhase.CENTERLINE_DRIVE):
            raw_centerline_ok = abs(lateral) <= self.centerline_lock_tolerance_m
            robust_centerline_ok = abs(verify_lateral) <= self.centerline_lock_tolerance_m
            if raw_centerline_ok and robust_centerline_ok:
                self.phase = DockPhase.CENTERLINE_HOLD
                self._direct_centerline_active = False
                self._centerline_verified = False
                self._yaw_verified = False
                self._centerline_lock_count = 0
                self._centerline_hold_started_at = None
                self._yaw_centerline_guard_count = 0
                # Drop all pre-stop history.  From here the verification median
                # is built only from the settled/fresh samples after the zero
                # command, so old sub-mm samples cannot mask current drift.
                self._verification_lateral_history.clear()
                self._verification_yaw_history.clear()
                self._verification_lateral_history.append(float(lateral))
                self._verification_yaw_history.append(float(yaw))
                self._verification_lateral_m = float(lateral)
                self._verification_yaw_rad = float(yaw)
                return VelocityCommand(0.0, 0.0)
            self._centerline_lock_count = 0
            self._centerline_hold_started_at = None

            # If startup is already close to the marker axis, do not consume
            # narrow-corridor side clearance with a needless in-place turn.
            # Merge gently onto the frozen axis while moving forward, like a car
            # settling into a lane.  Large offsets/yaw still use the original
            # turn-then-straight intercept planner.
            direct_entry_ok = bool(
                self.direct_centerline_enabled
                and self.phase == DockPhase.VISION_APPROACH
                and abs(float(lateral)) <= self.direct_centerline_max_lateral_m
                and abs(float(yaw)) <= self.direct_centerline_max_yaw_rad
                and observation.base_distance_m
                    > self._centerline_min_target_m() + 0.04
            )
            if self._direct_centerline_active or direct_entry_ok:
                self._direct_centerline_active = True
                self._centerline_target_m = None
                self.phase = DockPhase.CENTERLINE_DRIVE
                return self._direct_centerline_command(observation, lateral, yaw)

            if self._centerline_target_m is None and not self._plan_centerline_target(observation, lateral):
                return self._begin_recovery(observation)

        if self.phase == DockPhase.CENTERLINE_HOLD:
            stationary = bool(
                abs(observation.v) <= self.yaw_hold_stationary_linear_mps
                and abs(observation.omega) <= self.yaw_hold_stationary_angular_rps
            )
            raw_ok = abs(lateral) <= self.centerline_lock_tolerance_m
            robust_ok = abs(verify_lateral) <= self.centerline_lock_tolerance_m
            if not stationary:
                self._centerline_lock_count = 0
                self._centerline_hold_started_at = None
                return VelocityCommand(0.0, 0.0)
            if raw_ok and robust_ok:
                hold_now = time.monotonic()
                self._centerline_hold_started_at = self._centerline_hold_started_at or hold_now
                self._centerline_lock_count += 1
                if (
                    self._centerline_lock_count >= self.centerline_lock_stable_steps
                    and hold_now - self._centerline_hold_started_at >= self.centerline_hold_s
                ):
                    self._centerline_verified = True
                    self._yaw_verified = False
                    self.phase = DockPhase.YAW_ALIGN
                    self._centerline_target_m = None
                    self._centerline_hold_started_at = None
                    self._centerline_lock_count = 0
                    self._yaw_centerline_guard_count = 0
                    self._verification_yaw_history.clear()
                    self._verification_yaw_history.append(float(yaw))
                    self._verification_yaw_rad = float(yaw)
                return VelocityCommand(0.0, 0.0)

            # The settled current value is outside the 1 mm target.  Do not
            # begin yaw.  Resume the frozen-axis intercept; if the current
            # heading no longer crosses the axis, re-plan with an in-place turn.
            self._centerline_verified = False
            self._yaw_verified = False
            self._centerline_lock_count = 0
            self._centerline_hold_started_at = None
            if self.centerline_forward_converges(observation) and self._centerline_target_m is not None:
                self.phase = DockPhase.CENTERLINE_DRIVE
            else:
                self._centerline_target_m = None
                if not self._plan_centerline_target(observation, lateral):
                    return self._begin_recovery(observation)
                self.phase = DockPhase.CENTERLINE_TURN
            return VelocityCommand(0.0, 0.0)

        if self.phase == DockPhase.CENTERLINE_TURN:
            if self._direct_centerline_active:
                return self._direct_centerline_command(observation, lateral, yaw)
            desired = self._centerline_heading(observation, lateral)
            heading_error = wrap_angle(desired - yaw)
            if (
                abs(heading_error) <= p.align_before_drive_rad
                and abs(observation.omega) <= 0.06
            ):
                self.phase = DockPhase.CENTERLINE_DRIVE
                return self._centerline_straight_drive_command(observation, lateral)
            raw_omega = clamp(
                self.centerline_turn_gain * heading_error,
                -p.max_angular_rps,
                p.max_angular_rps,
            )
            guarded_omega, fov_limited = self._limit_turn_to_keep_tag_visible(observation, raw_omega)
            if fov_limited and abs(guarded_omega) <= 0.15 * max(abs(raw_omega), 1e-6):
                # We have rotated as far as camera visibility safely permits.
                # Do NOT turn back to camera centre.  Start translating toward
                # the planned marker axis from this safe heading immediately;
                # do not inject a one-frame zero command between turn and drive.
                self.phase = DockPhase.CENTERLINE_DRIVE
                return self._centerline_straight_drive_command(observation, lateral)
            return VelocityCommand(0.0, guarded_omega)

        if self.phase == DockPhase.CENTERLINE_DRIVE:
            if self._direct_centerline_active:
                return self._direct_centerline_command(observation, lateral, yaw)
            # Once the initial FOV-safe heading has been selected, this phase is
            # deliberately straight-only.  Do not mix camera centring or a new
            # yaw correction into the run: the *initial frozen marker axis* is
            # the only geometric objective until the rotation centre reaches it.
            # A retry is allowed only after the planned intercept itself has been
            # reached and the fixed-axis error is still outside tolerance.

            assert self._centerline_target_m is not None
            axial_remaining = observation.base_distance_m - self._centerline_target_m
            # Do not invalidate a short FOV-reserved intercept immediately.
            # The 2026-09-21 run repeatedly latched a valid ~2 cm straight
            # intercept, then the old 2 cm Euclidean threshold replanned it
            # back to CENTERLINE_TURN in the very same frame.  Replan only
            # after the longitudinal target has actually been reached/passed.
            if axial_remaining <= 0.003 and abs(lateral) > self.centerline_lock_tolerance_m:
                self._centerline_target_m = None
                if not self._plan_centerline_target(observation, lateral):
                    return self._begin_recovery(observation)
                self.phase = DockPhase.CENTERLINE_TURN
                return VelocityCommand(0.0, 0.0)

            # No continuously-curved centreline following here: the preceding
            # phase selected the intercept heading, and this phase is straight.
            return self._centerline_straight_drive_command(observation, lateral)

        # PHASE 2: rotation centre is already on the marker normal axis.
        # This first yaw is deliberately coarse: face the marker comfortably,
        # then rebuild the geometry from the less-oblique view.  Exact yaw is
        # deferred until the camera-X and refreshed-axis position errors converge.
        if self.phase == DockPhase.YAW_ALIGN:
            if abs(lateral) > self.yaw_centerline_guard_m:
                self._yaw_centerline_guard_count += 1
            else:
                self._yaw_centerline_guard_count = 0
            if self._yaw_centerline_guard_count >= self.yaw_centerline_guard_steps:
                self._centerline_verified = False
                self._coarse_yaw_verified = False
                self._yaw_verified = False
                self.phase = DockPhase.CENTERLINE_TURN
                self._centerline_target_m = None
                self._centerline_hold_started_at = None
                self._yaw_centerline_guard_count = 0
                self._clear_verification_pose()
                return VelocityCommand(0.0, 0.0)
            if abs(observation.v) > 0.005:
                return VelocityCommand(0.0, 0.0)
            if abs(verify_yaw) <= self.yaw_lock_tolerance_rad and abs(observation.omega) <= 0.01:
                self.phase = DockPhase.YAW_HOLD
                self._yaw_hold_started_at = time.monotonic()
                self._yaw_hold_violation_started_at = None
                self._yaw_lock_count = 1
                self._yaw_centerline_guard_count = 0
                self._verification_yaw_history.clear()
                self._verification_yaw_history.append(float(yaw))
                self._verification_yaw_rad = float(yaw)
                return VelocityCommand(0.0, 0.0)
            self._yaw_hold_started_at = None
            self._yaw_lock_count = 0
            yaw_for_align = float(verify_yaw)
            omega_mag = min(
                self.yaw_align_speed_rps,
                max(math.radians(0.45), 0.80 * abs(yaw_for_align)),
            )
            omega = -math.copysign(omega_mag, yaw_for_align)
            return VelocityCommand(0.0, omega)

        if self.phase == DockPhase.YAW_HOLD:
            if abs(lateral) > self.yaw_centerline_guard_m:
                self._yaw_centerline_guard_count += 1
            else:
                self._yaw_centerline_guard_count = 0
            if self._yaw_centerline_guard_count >= self.yaw_centerline_guard_steps:
                self._centerline_verified = False
                self._coarse_yaw_verified = False
                self._yaw_verified = False
                self._straight_axis_latched = False
                self._yaw_hold_started_at = None
                self._yaw_hold_violation_started_at = None
                self._yaw_lock_count = 0
                self._yaw_centerline_guard_count = 0
                self.phase = DockPhase.CENTERLINE_TURN
                self._centerline_target_m = None
                self._clear_verification_pose()
                return VelocityCommand(0.0, 0.0)

            hold_now = time.monotonic()
            lateral_ok = abs(verify_lateral) <= self.centerline_recenter_tolerance_m
            yaw_ok = abs(verify_yaw) <= self.yaw_lock_tolerance_rad
            stationary_ok = (
                abs(observation.v) <= self.yaw_hold_stationary_linear_mps
                and abs(observation.omega) <= self.yaw_hold_stationary_angular_rps
            )

            if lateral_ok and yaw_ok and stationary_ok:
                self._yaw_hold_violation_started_at = None
                self._yaw_lock_count += 1
                self._yaw_hold_started_at = self._yaw_hold_started_at or hold_now
                if (
                    self._yaw_lock_count >= self.yaw_lock_stable_steps
                    and hold_now - self._yaw_hold_started_at >= self.coarse_yaw_hold_s
                ):
                    self._coarse_yaw_verified = True
                    self._yaw_verified = False
                    self._straight_axis_latched = False
                    self._straight_latched_lateral_m = float(verify_lateral)
                    self._straight_latched_yaw_rad = float(verify_yaw)
                    self._straight_drift_started_at = None
                    self._last_straight_du_abs_px = abs(du_error)
                    self._yaw_hold_started_at = None
                    self._yaw_hold_violation_started_at = None
                    self._yaw_lock_count = 0
                    if self.require_post_yaw_axis_refresh:
                        self.phase = DockPhase.POST_YAW_AXIS_REFRESH
                        return VelocityCommand(0.0, 0.0)
                    self.phase = DockPhase.STRAIGHT_APPROACH
                    return self._straight_precision_command(observation, verify_lateral, verify_yaw)
                return VelocityCommand(0.0, 0.0)

            self._yaw_hold_violation_started_at = self._yaw_hold_violation_started_at or hold_now
            violation_s = hold_now - self._yaw_hold_violation_started_at
            if violation_s < self.yaw_hold_violation_grace_s:
                return VelocityCommand(0.0, 0.0)

            self._yaw_hold_started_at = None
            self._yaw_hold_violation_started_at = None
            self._yaw_lock_count = 0
            self._coarse_yaw_verified = False
            self._yaw_verified = False
            if not lateral_ok:
                self._centerline_verified = False
                self.phase = DockPhase.CENTERLINE_TURN
                self._centerline_target_m = None
            elif not yaw_ok:
                self.phase = DockPhase.YAW_ALIGN
            return VelocityCommand(0.0, 0.0)

        if self.phase == DockPhase.POST_YAW_AXIS_REFRESH:
            # AXIS-FREEZE mode: after the initial marker-normal axis is accepted,
            # never rebuild it.  Older persisted state/tests may still land in
            # this phase, so bypass it immediately into camera-X+yaw approach.
            if not self.require_post_yaw_axis_refresh:
                self.phase = DockPhase.STRAIGHT_APPROACH
                return self._straight_precision_command(observation, verify_lateral, verify_yaw)
            return VelocityCommand(0.0, 0.0)

        # PHASE 3: rotation-centre first, then square yaw *before* camera trim.
        # In the field run the RC reached ~2 mm while yaw was still ~1-1.5 deg;
        # that yaw alone created a large apparent camera-X residual and the old
        # controller incorrectly consumed room / entered reverse recovery.
        # Stop as soon as RC is captured, square the chassis, then refresh the
        # near-field axis while stationary.  Only after those steps may camera-X
        # receive steering authority.
        _rc_acquire_tolerance_m, rc_release_for_phase_m, _rc_steps = self._rc_precision_band()
        rc_ready = bool(
            self._final_rc_locked
            and abs(verify_lateral) <= rc_release_for_phase_m
        )
        camera_gate_now = (
            float(self._straight_camera_x_filtered_m)
            if self._straight_camera_x_filtered_m is not None
            and math.isfinite(float(self._straight_camera_x_filtered_m))
            else float(observation.camera_marker_x_m)
        )
        camera_ready = bool(
            abs(camera_gate_now) <= self.final_camera_x_tolerance_m
        )
        if self.phase == DockPhase.STRAIGHT_APPROACH:
            # Yaw-zero is an invariant of the camera-trim phase, not something
            # that is checked only after camera-X also happens to be good.  The
            # old condition let a stale yaw lock survive while camera error was
            # large; that made yaw-induced image error look like missing lateral
            # room and could trigger an unnecessary reverse.
            yaw_release_rad = max(
                math.radians(0.08),
                1.6 * self.precision_yaw_tolerance_rad,
            )
            if (
                rc_ready
                and self._final_yaw_zero_locked
                and abs(float(yaw)) > yaw_release_rad
            ):
                self._final_yaw_zero_locked = False
                self._reset_straight_steering_filter()

            if (
                self.forward_coupled_alignment_enabled
                and abs(float(verify_lateral)) <= self.final_latched_lateral_tolerance_m
                and camera_ready
                and abs(float(yaw)) <= self.final_latched_yaw_tolerance_rad
            ):
                # Geometry is good, but keep the camera-X + yaw servo alive until
                # final depth.  Switching early to an open-loop straight leg can
                # let a small heading drift regrow the camera-centre error.
                self._final_yaw_zero_locked = True
                self._yaw_verified = True

            if (
                not self.forward_coupled_alignment_enabled
                and rc_ready
                and not self._final_yaw_zero_locked
                and (
                    self.axis_yaw_straight_final_enabled
                    or observation.tag_depth_m <= self.precision_yaw_start_depth_m
                )
            ):
                # In axis->yaw->straight mode, exact yaw begins immediately
                # after RC capture; do not keep consuming forward room waiting
                # for a camera-depth threshold.
                self.phase = DockPhase.PRECISION_YAW_ALIGN
                self._precision_yaw_hold_started_at = None
                self._precision_yaw_lock_count = 0
                self._reset_straight_steering_filter()
                return VelocityCommand(0.0, 0.0)

        # PHASE 4: in-place yaw-zero while guarding the precision RC band.  Camera-X is
        # diagnostic only here; rotation about the physical centre must be
        # completed before deciding whether any longitudinal room is missing.
        if self.phase == DockPhase.PRECISION_YAW_ALIGN:
            if abs(observation.v) > 0.008:
                return VelocityCommand(0.0, 0.0)
            if abs(verify_lateral) > rc_release_for_phase_m:
                self._final_rc_locked = False
                self._final_rc_lock_count = 0
                self._final_yaw_zero_locked = False
                self.phase = DockPhase.STRAIGHT_APPROACH
                return VelocityCommand(0.0, 0.0)
            yaw_for_align = float(yaw)
            if abs(yaw_for_align) <= self.precision_yaw_tolerance_rad:
                self.phase = DockPhase.PRECISION_YAW_HOLD
                self._precision_yaw_hold_started_at = time.monotonic()
                self._precision_yaw_lock_count = 1
                return VelocityCommand(0.0, 0.0)
            proportional = 0.85 * abs(yaw_for_align)
            omega_mag = min(
                self.precision_yaw_speed_rps,
                max(math.radians(0.12), proportional),
            )
            return VelocityCommand(0.0, -math.copysign(omega_mag, yaw_for_align))

        if self.phase == DockPhase.PRECISION_YAW_HOLD:
            hold_now = time.monotonic()
            yaw_ok = abs(float(yaw)) <= self.precision_yaw_tolerance_rad
            stationary_ok = abs(observation.v) <= 0.008 and abs(observation.omega) <= 0.015
            rc_ok = abs(verify_lateral) <= rc_release_for_phase_m
            if yaw_ok and stationary_ok and rc_ok:
                self._precision_yaw_lock_count += 1
                self._precision_yaw_hold_started_at = self._precision_yaw_hold_started_at or hold_now
                if hold_now - self._precision_yaw_hold_started_at >= self.precision_yaw_hold_s:
                    self._yaw_verified = True
                    self._final_yaw_zero_locked = True
                    self._straight_latched_lateral_m = float(verify_lateral)
                    self._straight_latched_yaw_rad = float(yaw)
                    self._precision_yaw_hold_started_at = None
                    self._precision_yaw_lock_count = 0
                    # Discard camera residuals measured before the chassis was
                    # squared.  Otherwise the EMA can carry a yaw-induced pixel
                    # offset into the dual-precision phase and falsely request a
                    # large lateral correction/reverse.
                    self._reset_straight_steering_filter()

                    # v34: after RC capture + exact yaw, freeze the accepted
                    # marker axis and commit to a straight final leg.  Camera-X
                    # is *not* a steering prerequisite; it is checked
                    # independently at terminal acceptance.
                    if self.axis_yaw_straight_final_enabled:
                        self._near_axis_refreshed = True
                        self._straight_axis_latched = True
                        self._final_straight_rc_drift_count = 0
                        self.phase = DockPhase.FINAL_STRAIGHT_APPROACH
                        return VelocityCommand(0.0, 0.0)

                    # Legacy optional stationary near-field sync.
                    if self.final_axis_sync_after_yaw_enabled and not self._near_axis_refreshed:
                        self._straight_axis_latched = False
                        self.phase = DockPhase.STRAIGHT_APPROACH
                        return VelocityCommand(0.0, 0.0)

                    if camera_ready and abs(verify_lateral) <= self.final_latched_lateral_tolerance_m:
                        self._straight_axis_latched = True
                        self.phase = DockPhase.FINAL_STRAIGHT_APPROACH
                    else:
                        self._straight_axis_latched = False
                        self.phase = DockPhase.STRAIGHT_APPROACH
                return VelocityCommand(0.0, 0.0)

            self._precision_yaw_hold_started_at = None
            self._precision_yaw_lock_count = 0
            if not rc_ok:
                self._final_rc_locked = False
                self._final_rc_lock_count = 0
                self._final_yaw_zero_locked = False
                self._yaw_verified = False
                self.phase = DockPhase.STRAIGHT_APPROACH
            elif not yaw_ok:
                self._final_yaw_zero_locked = False
                self.phase = DockPhase.PRECISION_YAW_ALIGN
            return VelocityCommand(0.0, 0.0)

        # PHASE 5: after exact yaw, finish the remaining range essentially
        # straight.  Only if position drift exceeds the small realign band do we
        # return to the rotation-centre-first guided approach.
        if self.phase == DockPhase.FINAL_STRAIGHT_APPROACH:
            if self.axis_yaw_straight_final_enabled:
                # Keep camera residual warm for terminal diagnostics/gating, but
                # never feed it back into steering.  The physical sequence is:
                # RC on axis -> yaw zero -> fixed-axis straight drive.
                self._filtered_straight_camera_x(float(observation.camera_marker_x_m))

                # A real persistent RC walk means the robot is no longer on the
                # frozen marker axis.  Do not curve continuously to chase it;
                # stop, recapture RC, square yaw again, then resume straight.
                if (
                    abs(float(lateral)) > self.final_straight_rc_realign_m
                    or abs(float(verify_lateral)) > self.final_straight_rc_realign_m
                ):
                    self._final_straight_rc_drift_count += 1
                else:
                    self._final_straight_rc_drift_count = 0
                if self._final_straight_rc_drift_count >= self.final_straight_rc_realign_steps:
                    self._final_straight_rc_drift_count = 0
                    self._straight_axis_latched = False
                    self._final_rc_locked = False
                    self._final_rc_lock_count = 0
                    self._final_yaw_zero_locked = False
                    self._yaw_verified = False
                    self.phase = DockPhase.STRAIGHT_APPROACH
                    self._reset_straight_steering_filter()
                    return VelocityCommand(0.0, 0.0)

                # Final drive should look and behave like a straight line.
                # Steering is based on the verification-window median yaw, not
                # the instantaneous fused sample, so sensor sign jitter cannot
                # create left/right chatter.  A persistent larger heading error
                # still exits to the in-place precision-yaw phase.
                yaw_now = float(verify_yaw)
                if abs(yaw_now) > self.final_straight_heading_release_rad:
                    self._final_yaw_zero_locked = False
                    self._yaw_verified = False
                    self.phase = DockPhase.PRECISION_YAW_ALIGN
                    self._precision_yaw_hold_started_at = None
                    self._precision_yaw_lock_count = 0
                    return VelocityCommand(0.0, 0.0)

                remaining_depth = self._final_range_remaining(observation)
                v = min(
                    self.final_straight_max_linear_mps,
                    self.final_straight_range_speed_gain * remaining_depth,
                )
                # Inside the widened deadband the angular command is exactly
                # zero. Outside it, only a very small correction is allowed.
                omega = 0.0
                if abs(yaw_now) > self.final_straight_heading_deadband_rad:
                    omega = clamp(
                        -self.final_straight_heading_hold_gain * yaw_now,
                        -self.final_straight_heading_hold_limit_rps,
                        self.final_straight_heading_hold_limit_rps,
                    )
                return VelocityCommand(v, omega)

            if (
                abs(float(observation.camera_marker_x_m)) > self.final_straight_realign_error_m
                or abs(verify_lateral) > self.final_straight_realign_error_m
            ):
                self._straight_axis_latched = False
                self._yaw_verified = False
                self.phase = DockPhase.STRAIGHT_APPROACH
                return self._straight_precision_command(observation, verify_lateral, verify_yaw)
            remaining_depth = self._final_range_remaining(observation)
            v = min(self.final_straight_max_linear_mps, self.final_straight_range_speed_gain * remaining_depth)
            return VelocityCommand(v, 0.0)

        # If a large final-leg residual persists, keep the rotation-centre-first guided
        # command continuous instead of jumping back to coarse centreline/yaw and
        # creating another stop/start pulse.  The outer safety layer still stops
        # on true FOV, transport, obstacle, emergency, or sensor faults.
        camera_x_drift = abs(float(observation.camera_marker_x_m)) > self.straight_drift_lateral_stop_m
        severe_straight_drift = bool(
            (
                abs(verify_lateral) > self.straight_drift_lateral_stop_m
                and camera_x_drift
            )
            or abs(verify_yaw) > self.straight_drift_yaw_stop_rad
        )
        if severe_straight_drift:
            self._straight_drift_started_at = self._straight_drift_started_at or time.monotonic()
            if time.monotonic() - self._straight_drift_started_at >= self.straight_drift_hold_s:
                self._straight_axis_latched = False
                self._yaw_verified = False
                self._last_straight_du_abs_px = None
        else:
            self._straight_drift_started_at = None
        self._precision_settle_steps = 0
        return self._straight_precision_command(observation, verify_lateral, verify_yaw)

def visual_observation_vector(
    observation: VisualDockObservation,
    params: DockParams,
    last_action: np.ndarray,
    uncertainty: float,
) -> np.ndarray:
    """Stable-Baselines observation shared verbatim by training and runtime."""

    values = np.array(
        [
            np.clip(observation.remaining_m / 2.2, -1.0, 1.0),
            np.clip(observation.du_error_px / 320.0, -1.0, 1.0),
            math.sin(observation.pitch_error_rad),
            math.cos(observation.pitch_error_rad),
            np.clip(observation.v / params.max_linear_mps, -1.0, 1.0),
            np.clip(observation.omega / params.max_angular_rps, -1.0, 1.0),
            float(last_action[0]),
            float(last_action[1]),
            1.0 if observation.visible else -1.0,
            1.0 if observation.angle_reliable else -1.0,
            2.0 * float(np.clip(uncertainty, 0.0, 1.0)) - 1.0,
            float(np.clip(observation.fov_margin_normalized, -1.0, 1.0)),
        ],
        dtype=np.float32,
    )
    return values
