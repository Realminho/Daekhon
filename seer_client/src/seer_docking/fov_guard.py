"""Predictive image-space guard that keeps an AprilTag inside camera FOV."""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from .model import VelocityCommand, clamp


@dataclass(slots=True)
class FovGuardParams:
    enabled: bool = True
    activation_depth_m: float = 0.90
    soft_margin_px: float = 24.0
    hard_margin_px: float = 8.0
    prediction_horizon_s: float = 0.65
    simulation_dt_s: float = 0.025
    angular_samples: int = 31
    centerline_axis_reserve_extra_px: float = 40.0


@dataclass(slots=True)
class FovGuardResult:
    command: VelocityCommand
    limited: bool
    current_margin_px: float
    predicted_margin_px: float
    reason: str


def tag_object_points(tag_size_m: float) -> np.ndarray:
    half = 0.5 * float(tag_size_m)
    return np.array(
        [[-half, half, 0.0], [half, half, 0.0], [half, -half, 0.0], [-half, -half, 0.0]],
        dtype=float,
    )


def camera_points_from_tag(t_camera_marker: np.ndarray, tag_size_m: float) -> np.ndarray:
    transform = np.asarray(t_camera_marker, dtype=float)
    if transform.shape != (4, 4):
        raise ValueError("t_camera_marker must be 4x4")
    points = tag_object_points(tag_size_m)
    return (transform[:3, :3] @ points.T).T + transform[:3, 3]


def project_camera_points(points_camera: np.ndarray, camera_matrix: np.ndarray) -> np.ndarray:
    points = np.asarray(points_camera, dtype=float)
    k = np.asarray(camera_matrix, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3 or k.shape != (3, 3):
        raise ValueError("camera points must be Nx3 and camera_matrix must be 3x3")
    z = points[:, 2]
    pixels = np.full((len(points), 2), np.nan, dtype=float)
    valid = z > 1e-4
    pixels[valid, 0] = k[0, 0] * points[valid, 0] / z[valid] + k[0, 2]
    pixels[valid, 1] = k[1, 1] * points[valid, 1] / z[valid] + k[1, 2]
    return pixels


def image_margin_px(pixels: np.ndarray, image_width: int, image_height: int) -> float:
    points = np.asarray(pixels, dtype=float)
    if points.ndim != 2 or points.shape[1] != 2 or not np.isfinite(points).all():
        return float("-inf")
    distances = np.concatenate(
        [
            points[:, 0],
            (float(image_width) - 1.0) - points[:, 0],
            points[:, 1],
            (float(image_height) - 1.0) - points[:, 1],
        ]
    )
    return float(np.min(distances))


def _motion_transform(
    command: VelocityCommand,
    current_v: float,
    current_w: float,
    horizon_s: float,
    simulation_dt_s: float,
    max_linear_accel_mps2: float,
    max_angular_accel_rps2: float,
) -> np.ndarray:
    x = y = yaw = 0.0
    v, w = float(current_v), float(current_w)
    steps = max(1, int(math.ceil(horizon_s / simulation_dt_s)))
    dt = float(horizon_s) / steps
    for _ in range(steps):
        v += clamp(command.v - v, -max_linear_accel_mps2 * dt, max_linear_accel_mps2 * dt)
        w += clamp(command.omega - w, -max_angular_accel_rps2 * dt, max_angular_accel_rps2 * dt)
        yaw_mid = yaw + 0.5 * dt * w
        x += dt * v * math.cos(yaw_mid)
        y += dt * v * math.sin(yaw_mid)
        yaw += dt * w
    c, s = math.cos(yaw), math.sin(yaw)
    transform = np.eye(4, dtype=float)
    transform[:3, :3] = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    transform[:3, 3] = (x, y, 0.0)
    return transform


def predict_camera_points(
    points_camera: np.ndarray,
    t_base_camera: np.ndarray,
    command: VelocityCommand,
    current_v: float,
    current_w: float,
    params: FovGuardParams,
    max_linear_accel_mps2: float,
    max_angular_accel_rps2: float,
) -> np.ndarray:
    points = np.asarray(points_camera, dtype=float)
    t_b_c = np.asarray(t_base_camera, dtype=float)
    if t_b_c.shape != (4, 4):
        raise ValueError("t_base_camera must be 4x4")
    homogeneous = np.column_stack([points, np.ones(len(points), dtype=float)]).T
    points_old_base = t_b_c @ homogeneous
    t_old_new = _motion_transform(
        command,
        current_v,
        current_w,
        params.prediction_horizon_s,
        params.simulation_dt_s,
        max_linear_accel_mps2,
        max_angular_accel_rps2,
    )
    points_new_camera = np.linalg.inv(t_b_c) @ np.linalg.inv(t_old_new) @ points_old_base
    return points_new_camera[:3].T


class TagFovGuard:
    """Sample admissible commands and choose the closest FOV-safe command."""

    def __init__(self, params: FovGuardParams | None = None) -> None:
        self.params = params or FovGuardParams()

    def filter_points(
        self,
        command: VelocityCommand,
        points_camera: np.ndarray,
        t_base_camera: np.ndarray,
        camera_matrix: np.ndarray,
        image_size: tuple[int, int],
        current_v: float,
        current_w: float,
        max_linear_mps: float,
        max_angular_rps: float,
        max_linear_accel_mps2: float,
        max_angular_accel_rps2: float,
    ) -> FovGuardResult:
        p = self.params
        width, height = int(image_size[0]), int(image_size[1])
        current_pixels = project_camera_points(points_camera, camera_matrix)
        current_margin = image_margin_px(current_pixels, width, height)
        center_depth = float(np.mean(np.asarray(points_camera, dtype=float)[:, 2]))

        # SEER STATE occasionally reports a one-frame angular-velocity spike
        # far outside the docking envelope (the 2026-09-07 live run contained
        # |w| > 5 rad/s while commanded |w| stayed below 0.1 rad/s).  Feeding
        # that raw spike into the predictor makes a perfectly visible tag look
        # as though it will leave the frame immediately, which can create a
        # false FOV recovery loop.  The guard may use measured motion as its
        # seed, but only inside the same physical envelope it is allowed to
        # command during docking.
        seed_v = clamp(float(current_v), -float(max_linear_mps), float(max_linear_mps))
        seed_w = clamp(float(current_w), -float(max_angular_rps), float(max_angular_rps))

        def margin_for(candidate: VelocityCommand) -> float:
            predicted = predict_camera_points(
                points_camera,
                t_base_camera,
                candidate,
                seed_v,
                seed_w,
                p,
                max_linear_accel_mps2,
                max_angular_accel_rps2,
            )
            return image_margin_px(project_camera_points(predicted, camera_matrix), width, height)

        original_margin = margin_for(command)
        if not p.enabled or center_depth > p.activation_depth_m or original_margin >= p.soft_margin_px:
            return FovGuardResult(command, False, current_margin, original_margin, "clear")

        angular_count = max(9, int(p.angular_samples) | 1)
        # FOV is a boundary constraint, not a camera-centering controller.
        # Search only between zero and the requested yaw rate, so the guard may
        # slow/stop a turn that would lose the tag but can never reverse yaw to
        # pull the marker back toward the optical centre.
        if abs(command.omega) <= 1e-9:
            angular_values = np.array([0.0], dtype=float)
        else:
            angular_values = np.linspace(0.0, float(command.omega), angular_count)
            angular_values = np.unique(np.append(angular_values, [command.omega, 0.0]))
        # Preserve the requested linear sign so the same predictive shield can
        # safely limit forward motion or bounded reverse recovery.
        linear_values = np.unique(np.array([command.v, 0.5 * command.v, 0.0]))
        safe: list[tuple[float, float, VelocityCommand]] = []
        recovery: list[tuple[float, float, VelocityCommand]] = []
        for v in linear_values:
            for w in angular_values:
                candidate = VelocityCommand(float(v), float(w))
                margin = margin_for(candidate)
                distance = (
                    1.4 * abs(candidate.v - command.v) / max(max_linear_mps, 1e-6)
                    + abs(candidate.omega - command.omega) / max(max_angular_rps, 1e-6)
                )
                recovery.append((margin, -distance, candidate))
                if margin >= p.soft_margin_px:
                    safe.append((distance, -margin, candidate))
        if safe:
            _, negative_margin, selected = min(safe, key=lambda item: (item[0], item[1]))
            predicted_margin = -negative_margin
            return FovGuardResult(selected, True, current_margin, predicted_margin, "FOV soft-margin shield")

        best_margin, _, selected = max(recovery, key=lambda item: (item[0], item[1]))
        reason = "FOV recovery" if best_margin >= p.hard_margin_px else "FOV emergency recovery"
        return FovGuardResult(selected, True, current_margin, best_margin, reason)

    def margin_after_straight_distance_points(
        self,
        points_camera: np.ndarray,
        t_base_camera: np.ndarray,
        camera_matrix: np.ndarray,
        image_size: tuple[int, int],
        forward_distance_m: float,
    ) -> float:
        """Predict FOV margin after a pure straight translation."""

        width, height = int(image_size[0]), int(image_size[1])
        points = np.asarray(points_camera, dtype=float)
        t_b_c = np.asarray(t_base_camera, dtype=float)
        if t_b_c.shape != (4, 4):
            raise ValueError("t_base_camera must be 4x4")
        homogeneous = np.column_stack([points, np.ones(len(points), dtype=float)]).T
        points_old_base = t_b_c @ homogeneous
        t_old_new = np.eye(4, dtype=float)
        t_old_new[0, 3] = max(0.0, float(forward_distance_m))
        points_new_camera = np.linalg.inv(t_b_c) @ np.linalg.inv(t_old_new) @ points_old_base
        pixels = project_camera_points(points_new_camera[:3].T, camera_matrix)
        return image_margin_px(pixels, width, height)

    def margin_after_straight_distance_detection(
        self,
        t_camera_marker: np.ndarray,
        tag_size_m: float,
        t_base_camera: np.ndarray,
        camera_matrix: np.ndarray,
        image_size: tuple[int, int],
        forward_distance_m: float,
    ) -> float:
        return self.margin_after_straight_distance_points(
            camera_points_from_tag(t_camera_marker, tag_size_m),
            t_base_camera,
            camera_matrix,
            image_size,
            forward_distance_m,
        )

    def filter_converging_straight_points(
        self,
        command: VelocityCommand,
        points_camera: np.ndarray,
        t_base_camera: np.ndarray,
        camera_matrix: np.ndarray,
        image_size: tuple[int, int],
        current_v: float,
        current_w: float,
        max_linear_mps: float,
        max_angular_rps: float,
        max_linear_accel_mps2: float,
        max_angular_accel_rps2: float,
    ) -> FovGuardResult:
        """Keep a converging centreline straight intercept moving.

        The soft margin is used to stop the preceding outward turn early.  Once
        the heading is latched and straight motion reduces marker-axis error,
        requiring the command to recover all the way back to the soft margin
        makes the generic guard select ``v=0`` indefinitely.  Here we instead
        choose the fastest straight command that remains above the hard margin.
        """

        p = self.params
        width, height = int(image_size[0]), int(image_size[1])
        points = np.asarray(points_camera, dtype=float)
        current_margin = image_margin_px(project_camera_points(points, camera_matrix), width, height)
        center_depth = float(np.mean(points[:, 2]))
        # CENTERLINE_DRIVE is primarily a fixed marker-axis intercept, but
        # the visual-servo layer may request a very small inward yaw solely to
        # preserve tag visibility near the image edge.  Keep that bounded yaw
        # here instead of forcing it back to zero.
        path = VelocityCommand(max(0.0, float(command.v)), float(command.omega))

        seed_v = clamp(float(current_v), -float(max_linear_mps), float(max_linear_mps))
        seed_w = clamp(float(current_w), -float(max_angular_rps), float(max_angular_rps))

        def predicted_margin(candidate: VelocityCommand) -> float:
            predicted = predict_camera_points(
                points,
                t_base_camera,
                candidate,
                seed_v,
                seed_w,
                p,
                max_linear_accel_mps2,
                max_angular_accel_rps2,
            )
            return image_margin_px(project_camera_points(predicted, camera_matrix), width, height)

        if not p.enabled or center_depth > p.activation_depth_m:
            predicted = predicted_margin(path)
            return FovGuardResult(path, False, current_margin, predicted, "clear")

        # If the tag is already inside the hard boundary, do not keep driving
        # forward.  A bounded inward yaw may still be used in place so the next
        # camera frame can recover margin without losing the frozen axis state.
        if current_margin <= p.hard_margin_px:
            turn_only = VelocityCommand(0.0, path.omega)
            turn_margin = predicted_margin(turn_only) if abs(path.omega) > 1e-9 else current_margin
            if abs(path.omega) > 1e-9 and turn_margin > current_margin:
                return FovGuardResult(
                    turn_only, True, current_margin, turn_margin,
                    "FOV centerline inward-turn hold",
                )
            return FovGuardResult(
                VelocityCommand(0.0, 0.0),
                True,
                current_margin,
                current_margin,
                "FOV centerline hard-stop",
            )

        best_predicted = float("-inf")
        # Do not wait until the prediction is only a pixel above the hard
        # boundary.  Keep a modest reserve inside the soft/hard band so the
        # inward nudge starts *before* the marker is at risk of leaving view.
        # With the live 120/64 px margins this is about 71 px.
        drive_reserve_px = p.hard_margin_px + 0.12 * max(0.0, p.soft_margin_px - p.hard_margin_px)

        # Preserve forward progress first.  For each speed, try the smallest
        # inward yaw fraction that keeps the predicted tag corners above that
        # reserve.  This gives a smooth forward+turn motion near the edge
        # rather than stop/rotate/start behaviour.
        omega_fractions = (0.0, 0.35, 0.60, 0.85, 1.0) if abs(path.omega) > 1e-9 else (0.0,)
        for fraction in (1.0, 0.75, 0.50, 0.25):
            for omega_fraction in omega_fractions:
                candidate = VelocityCommand(path.v * fraction, path.omega * omega_fraction)
                predicted = predicted_margin(candidate)
                best_predicted = max(best_predicted, predicted)
                if predicted >= drive_reserve_px:
                    limited = bool(
                        fraction < 0.999
                        or omega_fraction < 0.999
                        or current_margin < p.soft_margin_px
                    )
                    if abs(candidate.omega) > 1e-9:
                        reason = "FOV centerline inward-nudge"
                    else:
                        reason = "clear" if not limited else "FOV centerline straight-through"
                    return FovGuardResult(candidate, limited, current_margin, predicted, reason)

        # No forward candidate is safe over the prediction horizon.  Hold
        # translation and use only the inward visibility nudge if it improves
        # margin; otherwise fail closed at zero.
        turn_only = VelocityCommand(0.0, path.omega)
        turn_margin = predicted_margin(turn_only) if abs(path.omega) > 1e-9 else current_margin
        if abs(path.omega) > 1e-9 and turn_margin > current_margin:
            return FovGuardResult(
                turn_only, True, current_margin, turn_margin,
                "FOV centerline inward-turn hold",
            )
        return FovGuardResult(
            VelocityCommand(0.0, 0.0),
            True,
            current_margin,
            best_predicted if math.isfinite(best_predicted) else current_margin,
            "FOV centerline hard-stop",
        )

    def filter_converging_straight_detection(
        self,
        command: VelocityCommand,
        t_camera_marker: np.ndarray,
        tag_size_m: float,
        t_base_camera: np.ndarray,
        camera_matrix: np.ndarray,
        image_size: tuple[int, int],
        current_v: float,
        current_w: float,
        max_linear_mps: float,
        max_angular_rps: float,
        max_linear_accel_mps2: float,
        max_angular_accel_rps2: float,
    ) -> FovGuardResult:
        return self.filter_converging_straight_points(
            command,
            camera_points_from_tag(t_camera_marker, tag_size_m),
            t_base_camera,
            camera_matrix,
            image_size,
            current_v,
            current_w,
            max_linear_mps,
            max_angular_rps,
            max_linear_accel_mps2,
            max_angular_accel_rps2,
        )

    def filter_marker_roi_tracking(
        self,
        command: VelocityCommand,
        corners_px: np.ndarray,
        image_size: tuple[int, int],
        *,
        tracking_valid: bool = False,
    ) -> FovGuardResult:
        """Use this frame's detected ROI during teach-and-repeat marker docking.

        A fresh PnP/stabilizer pair and four in-frame corners permit the marker
        controller's command without predictive FOV recovery. A held pose or
        approximate display ROI is not tracking evidence. Missing evidence
        stops motion; it never triggers an automatic recovery movement.
        Classic docking continues to use the predictive FOV methods below.
        """
        width, height = int(image_size[0]), int(image_size[1])
        try:
            corners = np.asarray(corners_px, dtype=float)
            roi_valid = bool(width > 0 and height > 0 and corners.shape == (4, 2)
                             and np.isfinite(corners).all())
            if roi_valid:
                area = .5 * abs(float(np.dot(corners[:, 0], np.roll(corners[:, 1], -1))
                                      - np.dot(corners[:, 1], np.roll(corners[:, 0], -1))))
                roi_valid = area > 1.0
            current_margin = image_margin_px(corners, width, height) if roi_valid else float('-inf')
            roi_valid = roi_valid and current_margin >= 0.0
        except (TypeError, ValueError, OverflowError):
            roi_valid, current_margin = False, float('-inf')
        command_valid = math.isfinite(float(command.v)) and math.isfinite(float(command.omega))
        if tracking_valid and roi_valid and command_valid:
            return FovGuardResult(command, False, current_margin, float('nan'), 'MARKER_ROI_TRACKING')
        return FovGuardResult(VelocityCommand(0.0, 0.0), True, current_margin,
                              float('nan'), 'MARKER_ROI_REACQUIRE_STOP')

    def filter_detection(
        self,
        command: VelocityCommand,
        t_camera_marker: np.ndarray,
        tag_size_m: float,
        t_base_camera: np.ndarray,
        camera_matrix: np.ndarray,
        image_size: tuple[int, int],
        current_v: float,
        current_w: float,
        max_linear_mps: float,
        max_angular_rps: float,
        max_linear_accel_mps2: float,
        max_angular_accel_rps2: float,
    ) -> FovGuardResult:
        return self.filter_points(
            command,
            camera_points_from_tag(t_camera_marker, tag_size_m),
            t_base_camera,
            camera_matrix,
            image_size,
            current_v,
            current_w,
            max_linear_mps,
            max_angular_rps,
            max_linear_accel_mps2,
            max_angular_accel_rps2,
        )
