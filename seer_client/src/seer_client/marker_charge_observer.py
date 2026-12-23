"""Current, in-memory camera ΔZ for mode-3 contact seating.

This observer never sends motor commands. Display HOLD, JSON status files and
preview JPEGs are deliberately excluded from the control sample path.
"""
from __future__ import annotations

import asyncio
import hashlib
import json
import math
import time
import uuid
from collections.abc import Mapping
from typing import Any


class Mode3DzSampleError(RuntimeError):
    """No current camera pose can safely guide the additional contact motion."""


def _target_identity(target: Any) -> str:
    if not isinstance(target, Mapping):
        return ""
    encoded = json.dumps(dict(target), sort_keys=True, separators=(",", ":"),
                         ensure_ascii=True, allow_nan=False, default=str)
    return hashlib.sha256(encoded.encode("utf-8")).hexdigest()


def require_mode3_dz_target_continuity(vehicle: Any, *, action_id: str, target: Any) -> None:
    """Keep the saved calibration used by LIVE across camera lease handoff."""
    if str(getattr(vehicle, "_mode3_dz_observer_action_id", "")) != str(action_id):
        return
    expected = str(getattr(vehicle, "_mode3_dz_observer_expected_target_identity", "") or "")
    if expected and _target_identity(target) != expected:
        invalidate_mode3_dz_sample(vehicle, action_id=action_id, reason="TARGET_CHANGED_AFTER_LIVE")
        raise Mode3DzSampleError("CONTACT_PUSH_CAMERA_DZ_TARGET_CHANGED: LIVE PASS 이후 마커 정답 변경 · 전진 금지")


def begin_mode3_dz_producer(vehicle: Any, *, action_id: str, producer_id: str,
                            target: Any, marker_target_mode: str) -> None:
    """Invalidate older samples before this camera producer opens its lease."""
    vehicle._mode3_dz_producer_id = str(producer_id)
    vehicle._mode3_dz_sample = {
        "action_id": str(action_id), "producer_id": str(producer_id), "seq": 0,
        "updated_at_mono": time.monotonic(), "dz_mm": None,
        "valid": False, "reason": "STARTING", "marker_target_mode": str(marker_target_mode),
        "target_identity": _target_identity(target),
    }


def invalidate_mode3_dz_sample(vehicle: Any, *, action_id: str,
                                producer_id: str | None = None,
                                reason: str = "OBSERVER_STOPPED") -> None:
    sample = getattr(vehicle, "_mode3_dz_sample", None)
    if not isinstance(sample, Mapping) or str(sample.get("action_id", "")) != str(action_id):
        return
    if producer_id is not None and str(sample.get("producer_id", "")) != str(producer_id):
        return  # An old producer's finally must not invalidate its successor.
    vehicle._mode3_dz_sample = dict(sample, valid=False, dz_mm=None,
                                   reason=str(reason), updated_at_mono=time.monotonic())


def _roi_valid(corners: Any, frame_shape: Any) -> bool:
    try:
        points = corners.tolist() if hasattr(corners, "tolist") else list(corners)
        if len(points) == 1 and len(points[0]) == 4:
            points = points[0]
        if len(points) != 4:
            return False
        points = [(float(p[0]), float(p[1])) for p in points if len(p) == 2]
        height, width = int(frame_shape[0]), int(frame_shape[1])
        if len(points) != 4 or width <= 1 or height <= 1:
            return False
        if any(not math.isfinite(v) for p in points for v in p):
            return False
        if any(not (0 <= x < width and 0 <= y < height) for x, y in points):
            return False
        cross = []
        for i in range(4):
            a, b, c = points[i], points[(i + 1) % 4], points[(i + 2) % 4]
            if math.hypot(b[0] - a[0], b[1] - a[1]) < 1.0:
                return False
            cross.append((b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0]))
        return all(v > 1e-6 for v in cross) or all(v < -1e-6 for v in cross)
    except (TypeError, ValueError, OverflowError, IndexError):
        return False


def publish_mode3_dz_frame(vehicle: Any, *, action_id: str, producer_id: str,
                           target: Any, measurement: Any, detection: Any,
                           frame_shape: Any, updated_at_mono: float | None = None) -> dict[str, Any] | None:
    """Publish only this frame's strict raw PnP; PASS alignment is not required."""
    previous = getattr(vehicle, "_mode3_dz_sample", None)
    if (not isinstance(previous, Mapping)
            or str(previous.get("producer_id", "")) != str(producer_id)
            or str(previous.get("action_id", "")) != str(action_id)
            or str(getattr(vehicle, "_mode3_dz_producer_id", "")) != str(producer_id)):
        return None
    sample = dict(previous, seq=int(previous.get("seq", 0)) + 1,
                  updated_at_mono=time.monotonic() if updated_at_mono is None else float(updated_at_mono),
                  valid=False, dz_mm=None, reason="PNP_INVALID_OR_MISSING")
    try:
        if previous.get("marker_target_mode") not in ("marker_charge_creep", "marker_pin_insert", "marker_two_stage", "marker_two_stage_final", "marker_reapproach"):
            sample["reason"] = "WRONG_MARKER_MODE"
        elif not isinstance(target, Mapping) or _target_identity(target) != previous.get("target_identity"):
            sample["reason"] = "TARGET_CHANGED_OR_MISSING"
        elif detection is None:
            sample["reason"] = "MARKER_MISSING"
        elif not _roi_valid(getattr(detection, "corners_px", None), frame_shape):
            sample["reason"] = "ROI_INVALID"
        elif not isinstance(measurement, Mapping):
            sample["reason"] = "PNP_INVALID_OR_MISSING"
        elif bool(measurement.get("display_held", False)):
            sample["reason"] = "HELD_DISPLAY_FORBIDDEN"
        elif not bool(getattr(detection, "angle_reliable", False)) or not bool(measurement.get("angle_reliable", False)):
            sample["reason"] = "PNP_ANGLE_UNRELIABLE"
        else:
            reprojection = float(detection.reprojection_error_px)
            coordinates = tuple(float(measurement[k]) for k in ("x_m", "y_m", "z_m", "yaw_deg"))
            target_z = float(target["z_m"])
            if not all(math.isfinite(v) for v in (*coordinates, target_z, reprojection)):
                sample["reason"] = "PNP_NONFINITE"
            elif not 0 <= reprojection <= 3.0:
                sample["reason"] = "PNP_REPROJECTION_REJECTED"
            elif not (0.045 <= coordinates[2] <= 6.0 and 0.045 <= target_z <= 6.0):
                sample["reason"] = "PNP_DEPTH_INVALID"
            elif int(detection.tag_id) != int(target["tag_id"]):
                sample["reason"] = "MARKER_ID_MISMATCH"
            else:
                sample.update(valid=True, reason="CURRENT_STRICT_PNP", dz_mm=(coordinates[2] - target_z) * 1000.0,
                              current_z_mm=coordinates[2] * 1000.0, target_z_mm=target_z * 1000.0,
                              reprojection_error_px=reprojection, tag_id=int(detection.tag_id))
                if previous.get("marker_target_mode") == "marker_pin_insert":
                    from .pin_insertion import alignment_fields
                    sample.update(alignment_fields(target, measurement))
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
        sample.update(valid=False, dz_mm=None)
        sample["reason"] = "PNP_INVALID_OR_MISSING"
    vehicle._mode3_dz_sample = sample
    return dict(sample)


def read_mode3_dz_sample(vehicle: Any, action_id: str, max_age_s: float = 0.5) -> dict[str, Any]:
    """Return a fresh snapshot, never a held/previous producer's camera pose."""
    sample = getattr(vehicle, "_mode3_dz_sample", None)
    if not isinstance(sample, Mapping):
        raise Mode3DzSampleError("CONTACT_PUSH_CAMERA_DZ_UNAVAILABLE: 현재 카메라 ΔZ 없음")
    if str(sample.get("action_id", "")) != str(action_id):
        raise Mode3DzSampleError("CONTACT_PUSH_CAMERA_DZ_WRONG_ACTION: 이전 도킹 Action 측정값")
    if not sample.get("producer_id") or sample.get("producer_id") != getattr(vehicle, "_mode3_dz_producer_id", None):
        raise Mode3DzSampleError("CONTACT_PUSH_CAMERA_DZ_WRONG_PRODUCER: 카메라 생산자 세션 불일치")
    try:
        age = time.monotonic() - float(sample["updated_at_mono"])
        limit = float(max_age_s)
        if not math.isfinite(age) or not math.isfinite(limit) or limit <= 0 or age < 0 or age > limit:
            raise Mode3DzSampleError(f"CONTACT_PUSH_CAMERA_DZ_STALE: 현재 ΔZ 프레임 나이 {age:.3f}초")
        if not bool(sample.get("valid")) or sample.get("marker_target_mode") not in ("marker_charge_creep", "marker_pin_insert", "marker_two_stage", "marker_two_stage_final", "marker_reapproach"):
            raise Mode3DzSampleError(f"CONTACT_PUSH_CAMERA_DZ_INVALID: {sample.get('reason', 'INVALID')}")
        dz = float(sample["dz_mm"])
        if not math.isfinite(dz) or int(sample.get("seq", 0)) <= 0:
            raise ValueError("nonfinite delta or invalid frame sequence")
    except Mode3DzSampleError:
        raise
    except (KeyError, TypeError, ValueError, OverflowError) as exc:
        raise Mode3DzSampleError("CONTACT_PUSH_CAMERA_DZ_INVALID: 잘못된 현재 프레임") from exc
    return dict(sample, age_s=age)


def start_mode3_dz_observer(vehicle: Any, action_id: str, *, config_path: Any = None,
                            runner: Any = None, marker_target_mode: str = "marker_charge_creep") -> asyncio.Task[Any]:
    """Start one non-driving monitor, or return this action's existing task."""
    if marker_target_mode not in ("marker_charge_creep", "marker_pin_insert", "marker_two_stage", "marker_two_stage_final", "marker_reapproach"):
        raise ValueError("invalid contact observer marker mode")
    action_id = str(action_id)
    if not action_id:
        raise ValueError("mode-3 camera observer requires an action_id")
    active = getattr(vehicle, "_mode3_dz_observer_task", None)
    if active is not None and not active.done():
        if getattr(vehicle, "_mode3_dz_observer_action_id", None) == action_id:
            if getattr(vehicle, '_mode3_dz_observer_target_mode', marker_target_mode) != marker_target_mode:
                raise Mode3DzSampleError('CONTACT_PUSH_CAMERA_MODE_CHANGED: 같은 Action의 3번/4번 변경 금지')
            return active
        raise Mode3DzSampleError("CONTACT_PUSH_CAMERA_DZ_OBSERVER_BUSY: 이전 카메라 관찰자 정지 필요")
    previous = getattr(vehicle, "_mode3_dz_sample", None)
    expected_target_identity = (
        str(previous.get("target_identity", "") or "")
        if isinstance(previous, Mapping)
        and str(previous.get("action_id", "")) == action_id
        and previous.get("marker_target_mode") == marker_target_mode else ""
    )
    # Do this synchronously: a previous run's final sample cannot survive the
    # scheduling gap before run_camera_docking creates its actual producer.
    begin_mode3_dz_producer(vehicle, action_id=action_id, producer_id=uuid.uuid4().hex,
                            target=None, marker_target_mode=marker_target_mode)
    vehicle._mode3_dz_observer_action_id = action_id
    vehicle._mode3_dz_observer_target_mode = marker_target_mode
    vehicle._mode3_dz_observer_expected_target_identity = expected_target_identity

    async def observe():
        failure = ""
        try:
            camera_runner = runner
            if camera_runner is None:
                from .docking_action import run_camera_docking
                camera_runner = run_camera_docking
            kwargs = dict(live=False, dock_mode="marker", marker_target_mode=marker_target_mode,
                          postdock_monitor=True, action_id=action_id)
            if config_path is not None:
                kwargs["config_path"] = config_path
            result = await camera_runner(vehicle, **kwargs)
            if hasattr(result, "success") and not result.success:
                failure = f"{getattr(result, 'phase', 'FAILED')}: {getattr(result, 'message', '')}"
            return result
        except Exception as exc:
            failure = str(exc) or type(exc).__name__
            raise
        finally:
            # run_camera_docking's finally closes the source and camera lease
            # before this owner releases its task reference.
            if getattr(vehicle, "_mode3_dz_observer_task", None) is asyncio.current_task():
                invalidate_mode3_dz_sample(vehicle, action_id=action_id,
                    reason=f"OBSERVER_FAILED: {failure}" if failure else "OBSERVER_STOPPED")
                vehicle._mode3_dz_observer_task = None

    task = asyncio.create_task(observe(), name=f"mode3-dz-observer:{action_id}")
    vehicle._mode3_dz_observer_task = task
    # Consume a background exception while preserving it for await/task.result.
    task.add_done_callback(lambda finished: finished.exception() if not finished.cancelled() else None)
    return task


async def stop_mode3_dz_observer(vehicle: Any, action_id: str | None = None) -> None:
    """Wait for camera cleanup before another LIVE owner may open the camera."""
    owner = str(getattr(vehicle, "_mode3_dz_observer_action_id", "") or "")
    if action_id is not None and owner != str(action_id):
        return
    task = getattr(vehicle, "_mode3_dz_observer_task", None)
    if task is asyncio.current_task():
        return  # A camera runner must never cancel/await its own owner task.
    invalidate_mode3_dz_sample(vehicle, action_id=owner, reason="OBSERVER_STOP_REQUESTED")
    if task is not None:
        if not task.done():
            task.cancel()
        try:
            await asyncio.wait_for(asyncio.shield(task), timeout=10.0)
        except asyncio.CancelledError:
            if not task.done():
                raise
        except TimeoutError as exc:
            raise Mode3DzSampleError("CONTACT_PUSH_CAMERA_DZ_OBSERVER_STOP_TIMEOUT: 카메라 해제 미확인") from exc
        except Exception:
            pass  # A failed monitor has still finished its lease cleanup.
    if getattr(vehicle, "_mode3_dz_observer_task", None) is task:
        vehicle._mode3_dz_observer_task = None
    vehicle._mode3_dz_observer_action_id = ""
    vehicle._mode3_dz_observer_expected_target_identity = ""
