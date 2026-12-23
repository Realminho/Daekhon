"""USB and Intel RealSense camera sources."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import json
import os
import subprocess
import sys
from typing import Any, Protocol

import numpy as np

from .vision import load_camera_calibration


@dataclass(slots=True)
class CameraFrame:
    color_bgr: np.ndarray
    depth_m: np.ndarray | None
    timestamp_s: float


class CameraSource(Protocol):
    camera_matrix: np.ndarray
    distortion: np.ndarray
    has_depth: bool

    def read(self) -> CameraFrame: ...

    def close(self) -> None: ...


def normalize_image_rotation_deg(value: Any) -> int:
    """Normalize operator camera-image rotation to 0/90/180/270 degrees.

    The rotation is applied to both RGB and aligned depth before marker
    detection/control, not only to the WebUI preview. Restricting the setting to
    right-angle rotations keeps the pixel transform exact and lets us transform
    the camera matrix without resampling depth values.
    """

    try:
        raw = int(round(float(value or 0))) % 360
    except (TypeError, ValueError) as exc:
        raise ValueError("camera.rotation_deg must be one of 0, 90, 180, 270") from exc
    if raw not in {0, 90, 180, 270}:
        raise ValueError("camera.rotation_deg must be one of 0, 90, 180, 270")
    return raw


def _rotated_camera_matrix(k: np.ndarray, width: int, height: int, rotation_deg: int) -> np.ndarray:
    """Return intrinsics for the exact right-angle rotated image."""

    m = np.asarray(k, dtype=float).copy()
    if m.shape != (3, 3):
        raise ValueError("camera_matrix must be 3x3")
    rotation_deg = normalize_image_rotation_deg(rotation_deg)
    if rotation_deg == 0:
        return m
    fx, fy = float(m[0, 0]), float(m[1, 1])
    cx, cy = float(m[0, 2]), float(m[1, 2])
    skew = float(m[0, 1])
    if abs(skew) > 1e-9:
        # The shipped RealSense/OpenCV calibrations use zero skew. Refuse to
        # silently apply a wrong transform if a custom skewed calibration is used.
        raise ValueError("camera image rotation requires zero-skew intrinsics")
    out = np.eye(3, dtype=float)
    if rotation_deg == 90:  # clockwise
        out[0, 0], out[1, 1] = fy, fx
        out[0, 2], out[1, 2] = float(height - 1) - cy, cx
    elif rotation_deg == 180:
        out[0, 0], out[1, 1] = fx, fy
        out[0, 2], out[1, 2] = float(width - 1) - cx, float(height - 1) - cy
    else:  # 270 clockwise / 90 counter-clockwise
        out[0, 0], out[1, 1] = fy, fx
        out[0, 2], out[1, 2] = cy, float(width - 1) - cx
    return out


def _rotated_distortion(distortion: np.ndarray, rotation_deg: int) -> np.ndarray:
    """Rotate Brown-Conrady tangential coefficients with the image axes.

    Radial coefficients are invariant. OpenCV's common [k1,k2,p1,p2,k3,...]
    layout stores p1/p2 at indices 2/3; the right-angle axis transform changes
    only those two coefficients.
    """

    d = np.asarray(distortion, dtype=float).copy()
    rotation_deg = normalize_image_rotation_deg(rotation_deg)
    flat = d.reshape(-1)
    if rotation_deg == 0 or flat.size < 4:
        return d
    p1, p2 = float(flat[2]), float(flat[3])
    if rotation_deg == 90:
        flat[2], flat[3] = p2, -p1
    elif rotation_deg == 180:
        flat[2], flat[3] = -p1, -p2
    else:
        flat[2], flat[3] = -p2, p1
    return d


class RotatedCameraSource:
    """Camera-source view with RGB/depth and intrinsics rotated together."""

    def __init__(self, source: CameraSource, *, width: int, height: int, rotation_deg: int) -> None:
        self._source = source
        self.rotation_deg = normalize_image_rotation_deg(rotation_deg)
        self.has_depth = bool(getattr(source, "has_depth", False))
        self.camera_matrix = _rotated_camera_matrix(
            np.asarray(source.camera_matrix, dtype=float), int(width), int(height), self.rotation_deg
        )
        self.distortion = _rotated_distortion(np.asarray(source.distortion, dtype=float), self.rotation_deg)
        self.serial = getattr(source, "serial", None)
        self.product_line = getattr(source, "product_line", None)
        self.depth_scale_m = getattr(source, "depth_scale_m", None)

    def read(self) -> CameraFrame:
        return self._rotate_frame(self._source.read())

    def _rotate_frame(self, frame: CameraFrame) -> CameraFrame:
        if self.rotation_deg == 0:
            return frame
        # np.rot90 uses counter-clockwise k; map our operator-facing clockwise degrees.
        k = {90: 3, 180: 2, 270: 1}[self.rotation_deg]
        color = np.ascontiguousarray(np.rot90(frame.color_bgr, k=k))
        depth = None if frame.depth_m is None else np.ascontiguousarray(np.rot90(frame.depth_m, k=k))
        return CameraFrame(color, depth, frame.timestamp_s)

    def close(self) -> None:
        self._source.close()

    def __getattr__(self, name: str) -> Any:
        value = getattr(self._source, name)
        if name == "poll_color_frame":
            def poll_rotated():
                frame = value()
                return self._rotate_frame(frame) if frame is not None else None
            return poll_rotated
        return value


class OpenCVCameraSource:
    """Ordinary USB camera using a saved OpenCV calibration."""

    has_depth = False

    def __init__(
        self,
        index: int,
        calibration_path: str | Path,
        width: int | None = None,
        height: int | None = None,
        fps: int | None = None,
    ) -> None:
        try:
            import cv2
        except ImportError as exc:  # pragma: no cover
            raise ImportError("Install camera support with: pip install -e .[vision]") from exc
        self._cv2 = cv2
        self.camera_matrix, self.distortion = load_camera_calibration(calibration_path)
        self._capture = cv2.VideoCapture(int(index))
        if width:
            self._capture.set(cv2.CAP_PROP_FRAME_WIDTH, int(width))
        if height:
            self._capture.set(cv2.CAP_PROP_FRAME_HEIGHT, int(height))
        if fps:
            self._capture.set(cv2.CAP_PROP_FPS, int(fps))
        if not self._capture.isOpened():
            raise RuntimeError(f"USB camera index {index} could not be opened")

    def read(self) -> CameraFrame:
        import time

        ok, color = self._capture.read()
        if not ok:
            raise RuntimeError("USB camera frame read failed")
        return CameraFrame(color, None, time.monotonic())

    def close(self) -> None:
        self._capture.release()


def _wait_for_realsense_frames(
    pipeline: Any,
    *,
    timeout_ms: int,
    attempts: int = 1,
    retry_delay_s: float = 0.0,
) -> Any:
    """Wait for a RealSense frameset, retrying startup-only frame timeouts.

    D4xx cameras connected through USB 2.x can advertise a valid stream profile
    and successfully start the pipeline, but still need a few seconds before the
    first synchronized RGB-D frameset becomes available.  A normal LIVE docking
    read must remain fail-fast for safety, so callers opt in to extra attempts
    only while waiting for the *first* frame.
    """

    import time

    timeout_ms = max(100, int(timeout_ms))
    attempts = max(1, int(attempts))
    retry_delay_s = max(0.0, float(retry_delay_s))
    last_exc: Exception | None = None
    for attempt in range(attempts):
        try:
            return pipeline.wait_for_frames(timeout_ms)
        except RuntimeError as exc:
            last_exc = exc
            message = str(exc).lower()
            is_frame_timeout = "frame didn't arrive" in message or "frame did not arrive" in message
            if not is_frame_timeout or attempt + 1 >= attempts:
                raise
            if retry_delay_s:
                time.sleep(retry_delay_s)
    if last_exc is not None:  # pragma: no cover - defensive
        raise last_exc
    raise RuntimeError("RealSense frame wait failed without an exception")


class RealSenseCameraSource:
    """RealSense color plus depth aligned into the color pixel coordinates."""

    has_depth = True

    def __init__(
        self,
        serial: str | None = None,
        width: int = 640,
        height: int = 480,
        fps: int = 30,
        timeout_ms: int = 1500,
        color_format: str = "bgr8",
        first_frame_timeout_ms: int = 6000,
        first_frame_attempts: int = 2,
        first_frame_retry_delay_ms: int = 200,
    ) -> None:
        try:
            import pyrealsense2 as rs
        except ImportError as exc:  # pragma: no cover
            raise ImportError(
                "Intel RealSense support is missing. Install with: "
                'pip install -e ".[vision,realsense]"'
            ) from exc
        self._rs = rs
        self._timeout_ms = max(100, int(timeout_ms))
        # The very first RGB-D frame can be slow on D4xx cameras, especially
        # when Windows enumerates the camera as USB 2.x.  Give startup a larger
        # grace window without weakening the fail-fast timeout used after the
        # stream is already running.
        self._first_frame_timeout_ms = max(self._timeout_ms, int(first_frame_timeout_ms))
        self._first_frame_attempts = max(1, int(first_frame_attempts))
        self._first_frame_retry_delay_s = max(0.0, float(first_frame_retry_delay_ms) / 1000.0)
        self._first_frame_pending = True
        self._pipeline = rs.pipeline()
        config = rs.config()
        if serial:
            config.enable_device(str(serial))
        color_format_name = str(color_format or "bgr8").strip().lower()
        if color_format_name not in {"bgr8", "rgb8"}:
            raise ValueError(f"unsupported RealSense color format: {color_format_name!r}")
        color_format_value = getattr(rs.format, color_format_name)
        config.enable_stream(rs.stream.depth, int(width), int(height), rs.format.z16, int(fps))
        config.enable_stream(rs.stream.color, int(width), int(height), color_format_value, int(fps))
        try:
            self._profile = self._pipeline.start(config)
        except Exception as exc:
            requested = f"{int(width)}x{int(height)}@{int(fps)} RGB-D"
            selected = f" serial={serial}" if serial else ""
            raise RuntimeError(
                "RealSense start failed for "
                f"{requested}{selected}. Driver detail: {type(exc).__name__}: {exc}. "
                "Check camera occupancy, USB 3 connection, serial selection, and supported stream profile."
            ) from exc
        self._align = rs.align(rs.stream.color)
        self.width = int(width)
        self.height = int(height)
        self.fps = int(fps)
        self.color_format = color_format_name
        sensor = self._profile.get_device().first_depth_sensor()
        self.depth_scale_m = float(sensor.get_depth_scale())
        color_profile = self._profile.get_stream(rs.stream.color).as_video_stream_profile()
        intr = color_profile.get_intrinsics()
        self.camera_matrix = np.array(
            [[intr.fx, 0.0, intr.ppx], [0.0, intr.fy, intr.ppy], [0.0, 0.0, 1.0]],
            dtype=float,
        )
        coefficients = list(intr.coeffs)
        self.distortion = np.asarray(coefficients[:5], dtype=float)
        self.serial = self._profile.get_device().get_info(rs.camera_info.serial_number)
        self.product_line = self._profile.get_device().get_info(rs.camera_info.product_line)

    def read(self) -> CameraFrame:
        import time

        first_frame = bool(self._first_frame_pending)
        timeout_ms = self._first_frame_timeout_ms if first_frame else self._timeout_ms
        attempts = self._first_frame_attempts if first_frame else 1
        frames = _wait_for_realsense_frames(
            self._pipeline,
            timeout_ms=timeout_ms,
            attempts=attempts,
            retry_delay_s=self._first_frame_retry_delay_s if first_frame else 0.0,
        )
        aligned = self._align.process(frames)
        depth_frame = aligned.get_depth_frame()
        color_frame = aligned.get_color_frame()
        if not depth_frame or not color_frame:
            # Do not latch startup complete until we actually have both streams.
            raise RuntimeError("RealSense returned an incomplete aligned RGB-D frame")
        self._first_frame_pending = False
        color = np.asanyarray(color_frame.get_data())
        if self.color_format == "rgb8":
            color = np.ascontiguousarray(color[..., ::-1])
        depth_m = np.asanyarray(depth_frame.get_data()).astype(np.float32) * self.depth_scale_m
        return CameraFrame(color, depth_m, time.monotonic())

    def poll_color_frame(self) -> CameraFrame | None:
        """Poll this active pipeline for a new RGB frame without a wait."""
        import time

        frames = self._pipeline.poll_for_frames()
        if not frames:
            return None
        color_frame = frames.get_color_frame()
        if not color_frame:
            return None
        sequence = color_frame.get_frame_number()
        if sequence == getattr(self, '_last_color_frame_number', None):
            return None
        self._last_color_frame_number = sequence
        color = np.asanyarray(color_frame.get_data())
        if self.color_format == "rgb8":
            color = np.ascontiguousarray(color[..., ::-1])
        return CameraFrame(color, None, time.monotonic())

    def close(self) -> None:
        self._pipeline.stop()


def probe_realsense_camera(
    camera_cfg: dict[str, Any],
    *,
    timeout_s: float = 6.0,
) -> dict[str, Any]:
    """Open/read/close RealSense in a disposable child process.

    ``pyrealsense2.pipeline.start()`` has no Python-level timeout argument. A
    driver/USB deadlock can therefore leave the Adapter permanently stuck in
    CAMERA_OPEN. The probe owns the device only in a short-lived subprocess;
    if it does not finish in ``timeout_s`` the subprocess is terminated without
    leaking a camera-owning thread into the Adapter process.
    """

    cfg = {
        "serial": str(camera_cfg.get("serial", "") or ""),
        "width": int(camera_cfg.get("width", 640)),
        "height": int(camera_cfg.get("height", 480)),
        "fps": int(camera_cfg.get("fps", 30)),
        "frame_timeout_ms": int(camera_cfg.get("timeout_ms", 1500)),
    }
    script = r"""
import json
import sys
import time

cfg = json.loads(sys.stdin.read())
result = {
    "ok": False,
    "requested": {
        "serial": cfg.get("serial", ""),
        "width": int(cfg.get("width", 640)),
        "height": int(cfg.get("height", 480)),
        "fps": int(cfg.get("fps", 30)),
    },
}
pipeline = None
started = False
try:
    import pyrealsense2 as rs
    ctx = rs.context()
    devices = list(ctx.query_devices())
    found = []
    for dev in devices:
        try:
            serial = dev.get_info(rs.camera_info.serial_number)
        except Exception:
            serial = "?"
        try:
            name = dev.get_info(rs.camera_info.name)
        except Exception:
            name = "RealSense"
        found.append({"serial": serial, "name": name})
    result["devices"] = found
    if not devices:
        result.update(code="NO_DEVICE", message="No Intel RealSense device was detected by pyrealsense2.")
        print(json.dumps(result, ensure_ascii=False))
        raise SystemExit(0)
    requested_serial = str(cfg.get("serial", "") or "")
    if requested_serial and requested_serial not in {str(x.get("serial", "")) for x in found}:
        result.update(
            code="SERIAL_NOT_FOUND",
            message=f"Requested RealSense serial {requested_serial!r} was not detected; detected={found}",
        )
        print(json.dumps(result, ensure_ascii=False))
        raise SystemExit(0)

    pipeline = rs.pipeline()
    config = rs.config()
    if requested_serial:
        config.enable_device(requested_serial)
    width = int(cfg.get("width", 640))
    height = int(cfg.get("height", 480))
    fps = int(cfg.get("fps", 30))
    config.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)
    config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
    t0 = time.monotonic()
    profile = pipeline.start(config)
    started = True
    open_ms = (time.monotonic() - t0) * 1000.0
    frames = pipeline.wait_for_frames(int(cfg.get("frame_timeout_ms", 1500)))
    depth = frames.get_depth_frame()
    color = frames.get_color_frame()
    if not depth or not color:
        raise RuntimeError("RealSense opened but did not return a complete RGB-D frame")
    dev = profile.get_device()
    try:
        serial = dev.get_info(rs.camera_info.serial_number)
    except Exception:
        serial = "?"
    try:
        product = dev.get_info(rs.camera_info.product_line)
    except Exception:
        product = "?"
    result.update(
        ok=True,
        code="OK",
        message="RealSense open + first RGB-D frame probe succeeded.",
        serial=serial,
        product_line=product,
        open_ms=round(open_ms, 1),
    )
except SystemExit:
    pass
except Exception as exc:
    result.update(
        code="OPEN_FAILED",
        message=f"{type(exc).__name__}: {exc}",
    )
finally:
    if started and pipeline is not None:
        try:
            pipeline.stop()
        except Exception:
            pass
if result.get("code") not in {"NO_DEVICE", "SERIAL_NOT_FOUND"}:
    print(json.dumps(result, ensure_ascii=False))
"""
    timeout_s = max(1.0, float(timeout_s))
    kwargs: dict[str, Any] = {
        "input": json.dumps(cfg, ensure_ascii=False),
        "text": True,
        "capture_output": True,
        "timeout": timeout_s,
        "check": False,
    }
    if os.name == "nt":
        kwargs["creationflags"] = int(getattr(subprocess, "CREATE_NO_WINDOW", 0))
    try:
        completed = subprocess.run([sys.executable, "-c", script], **kwargs)
    except subprocess.TimeoutExpired:
        return {
            "ok": False,
            "code": "OPEN_TIMEOUT",
            "message": (
                f"RealSense open probe timed out after {timeout_s:.1f}s. "
                "The camera may be occupied by RealSense Viewer/another Python process, "
                "the USB link may be stalled, or the requested RGB-D profile may not start."
            ),
            "requested": cfg,
        }
    except Exception as exc:
        return {
            "ok": False,
            "code": "PROBE_LAUNCH_FAILED",
            "message": f"{type(exc).__name__}: {exc}",
            "requested": cfg,
        }

    stdout = str(completed.stdout or "").strip().splitlines()
    parsed: dict[str, Any] | None = None
    for line in reversed(stdout):
        try:
            value = json.loads(line)
        except json.JSONDecodeError:
            continue
        if isinstance(value, dict):
            parsed = value
            break
    if parsed is None:
        stderr = str(completed.stderr or "").strip()
        return {
            "ok": False,
            "code": "PROBE_BAD_OUTPUT",
            "message": stderr or f"RealSense probe exited with code {completed.returncode} without diagnostics.",
            "requested": cfg,
        }
    if completed.returncode not in (0, None) and parsed.get("ok"):
        parsed = dict(parsed)
        parsed["ok"] = False
        parsed["code"] = "PROBE_PROCESS_FAILED"
        parsed["message"] = str(completed.stderr or "").strip() or f"probe exit code {completed.returncode}"
    return parsed



def _realsense_usb_type(device: Any, rs: Any) -> str:
    try:
        return str(device.get_info(rs.camera_info.usb_type_descriptor) or "")
    except Exception:
        return ""


def _select_realsense_rgbd_profile(
    device: Any,
    rs: Any,
    requested: dict[str, Any],
    *,
    allow_fallback: bool,
) -> dict[str, Any] | None:
    """Select a common depth/color profile advertised by the connected camera.

    D4xx cameras on USB 2.x advertise fewer simultaneous RGB-D modes than on
    USB 3.x.  The requested profile wins when available.  Otherwise a
    conservative fallback is selected; USB 2.x prefers 640x480@15.
    """

    depth: set[tuple[int, int, int]] = set()
    color: dict[tuple[int, int, int], set[str]] = {}
    for sensor in device.query_sensors():
        for profile in sensor.get_stream_profiles():
            try:
                video = profile.as_video_stream_profile()
                key = (int(video.width()), int(video.height()), int(profile.fps()))
                stream_type = profile.stream_type()
                fmt = profile.format()
                if stream_type == rs.stream.depth and fmt == rs.format.z16:
                    depth.add(key)
                elif stream_type == rs.stream.color:
                    formats = color.setdefault(key, set())
                    if fmt == rs.format.bgr8:
                        formats.add("bgr8")
                    elif fmt == rs.format.rgb8:
                        formats.add("rgb8")
            except Exception:
                continue

    common = sorted(depth.intersection(color))
    if not common:
        return None

    rw = int(requested["width"])
    rh = int(requested["height"])
    rfps = int(requested["fps"])
    exact = (rw, rh, rfps)
    if exact in common:
        formats = color[exact]
        return {
            "width": rw,
            "height": rh,
            "fps": rfps,
            "color_format": "bgr8" if "bgr8" in formats else "rgb8",
            "fallback": False,
        }
    if not allow_fallback:
        return None

    usb_type = _realsense_usb_type(device, rs)
    preferred: list[tuple[int, int, int]] = []
    if usb_type.startswith("2"):
        preferred.extend([
            (640, 480, 15),
            (640, 480, 30),
            (640, 360, 15),
            (640, 360, 30),
        ])
    else:
        preferred.extend([
            (640, 480, 30),
            (848, 480, 30),
            (640, 480, 15),
            (640, 360, 30),
        ])

    same_size = sorted(
        [key for key in common if key[0] == rw and key[1] == rh],
        key=lambda key: (abs(key[2] - rfps), -key[2]),
    )
    preferred.extend(same_size)
    preferred.extend(common)

    seen: set[tuple[int, int, int]] = set()
    for key in preferred:
        if key in seen or key not in common:
            continue
        seen.add(key)
        formats = color[key]
        return {
            "width": key[0],
            "height": key[1],
            "fps": key[2],
            "color_format": "bgr8" if "bgr8" in formats else "rgb8",
            "fallback": True,
        }
    return None


def probe_realsense_camera_quick(camera_cfg: dict[str, Any]) -> dict[str, Any]:
    """Fast RealSense preflight with automatic compatible-profile fallback.

    This never opens the stream.  If the configured RGB-D mode is unavailable,
    a compatible lower-bandwidth mode is returned instead of failing preview.
    """

    import time

    requested = {
        "serial": str(camera_cfg.get("serial", "") or ""),
        "width": int(camera_cfg.get("width", 640)),
        "height": int(camera_cfg.get("height", 480)),
        "fps": int(camera_cfg.get("fps", 30)),
    }
    allow_fallback = bool(camera_cfg.get("auto_profile_fallback", True))
    started = time.monotonic()
    try:
        import pyrealsense2 as rs

        ctx = rs.context()
        devices = list(ctx.query_devices())
        found: list[dict[str, str]] = []
        for dev in devices:
            try:
                serial = str(dev.get_info(rs.camera_info.serial_number))
            except Exception:
                serial = "?"
            try:
                name = str(dev.get_info(rs.camera_info.name))
            except Exception:
                name = "RealSense"
            found.append({
                "serial": serial,
                "name": name,
                "usb_type": _realsense_usb_type(dev, rs),
            })

        if not devices:
            return {
                "ok": False,
                "code": "NO_DEVICE",
                "message": "No Intel RealSense device was detected by pyrealsense2.",
                "requested": requested,
                "devices": found,
                "probe_mode": "quick-enumeration",
                "probe_ms": round(1000.0 * (time.monotonic() - started), 1),
            }

        requested_serial = requested["serial"]
        selected_device = None
        for dev, info in zip(devices, found):
            if not requested_serial or info["serial"] == requested_serial:
                selected_device = dev
                break
        if selected_device is None:
            return {
                "ok": False,
                "code": "SERIAL_NOT_FOUND",
                "message": f"Requested RealSense serial {requested_serial!r} was not detected; detected={found}",
                "requested": requested,
                "devices": found,
                "probe_mode": "quick-enumeration",
                "probe_ms": round(1000.0 * (time.monotonic() - started), 1),
            }

        try:
            selected_profile = _select_realsense_rgbd_profile(
                selected_device, rs, requested, allow_fallback=allow_fallback
            )
        except Exception as exc:
            return {
                "ok": True,
                "code": "PROFILE_ENUM_WARNING",
                "message": (
                    f"Could not enumerate stream profiles ({type(exc).__name__}: {exc}); "
                    "trying configured profile directly."
                ),
                "requested": requested,
                "selected": dict(requested, color_format="bgr8", fallback=False),
                "devices": found,
                "probe_mode": "quick-enumeration",
                "probe_ms": round(1000.0 * (time.monotonic() - started), 1),
            }

        if selected_profile is None:
            return {
                "ok": False,
                "code": "PROFILE_UNAVAILABLE",
                "message": (
                    f"Requested {requested['width']}x{requested['height']}@{requested['fps']} RGB-D profile "
                    "is unavailable and no common depth-z16/color RGB profile was found. "
                    "Close RealSense Viewer and verify the USB connection."
                ),
                "requested": requested,
                "devices": found,
                "probe_mode": "quick-enumeration",
                "probe_ms": round(1000.0 * (time.monotonic() - started), 1),
            }

        fallback = bool(selected_profile.get("fallback", False))
        usb_type = _realsense_usb_type(selected_device, rs)
        if fallback:
            code = "PROFILE_FALLBACK"
            message = (
                f"Configured {requested['width']}x{requested['height']}@{requested['fps']} is unavailable; "
                f"using {selected_profile['width']}x{selected_profile['height']}@{selected_profile['fps']} "
                f"{selected_profile['color_format']} RGB-D instead"
                + (f" (USB {usb_type})" if usb_type else "")
                + "."
            )
        else:
            code = "OK_FAST"
            message = "Configured RealSense RGB-D profile is advertised; Adapter will open it once."

        return {
            "ok": True,
            "code": code,
            "message": message,
            "requested": requested,
            "selected": selected_profile,
            "fallback_used": fallback,
            "usb_type": usb_type,
            "devices": found,
            "probe_mode": "quick-enumeration",
            "probe_ms": round(1000.0 * (time.monotonic() - started), 1),
        }
    except Exception as exc:
        return {
            "ok": False,
            "code": "QUICK_PROBE_FAILED",
            "message": f"{type(exc).__name__}: {exc}",
            "requested": requested,
            "probe_mode": "quick-enumeration",
            "probe_ms": round(1000.0 * (time.monotonic() - started), 1),
        }

def create_camera_source(
    camera_cfg: dict[str, Any],
    legacy_calibration: str | None = None,
) -> CameraSource:
    camera_type = str(camera_cfg.get("type", "usb")).lower()
    width = int(camera_cfg.get("width", 640))
    height = int(camera_cfg.get("height", 480))
    rotation_deg = normalize_image_rotation_deg(camera_cfg.get("rotation_deg", 0))
    if camera_type in ("realsense", "intel_realsense", "rgbd"):
        source: CameraSource = RealSenseCameraSource(
            serial=camera_cfg.get("serial") or None,
            width=width,
            height=height,
            fps=int(camera_cfg.get("fps", 30)),
            timeout_ms=int(camera_cfg.get("timeout_ms", 1500)),
            color_format=str(camera_cfg.get("color_format", "bgr8") or "bgr8"),
            first_frame_timeout_ms=int(camera_cfg.get("first_frame_timeout_ms", 6000)),
            first_frame_attempts=int(camera_cfg.get("first_frame_attempts", 2)),
            first_frame_retry_delay_ms=int(camera_cfg.get("first_frame_retry_delay_ms", 200)),
        )
    else:
        if camera_type not in ("usb", "opencv"):
            raise ValueError(
                f"unsupported camera.type={camera_type!r}; use 'realsense' or calibrated 'usb'"
            )
        calibration = camera_cfg.get("calibration") or legacy_calibration
        if not calibration:
            raise ValueError("USB camera mode requires camera.calibration")
        source = OpenCVCameraSource(
            index=int(camera_cfg.get("index", 0)),
            calibration_path=calibration,
            width=width,
            height=height,
            fps=camera_cfg.get("fps"),
        )
    if rotation_deg:
        source = RotatedCameraSource(
            source, width=width, height=height, rotation_deg=rotation_deg
        )
    return source


def median_depth_at_pixel(
    depth_m: np.ndarray | None,
    pixel_xy: tuple[float, float] | np.ndarray,
    radius_px: int = 5,
    min_valid_m: float = 0.10,
    max_valid_m: float = 10.0,
) -> float | None:
    """Median valid aligned depth in a square patch around one color pixel."""

    if depth_m is None or depth_m.ndim != 2:
        return None
    u, v = np.asarray(pixel_xy, dtype=float).reshape(2)
    if not np.isfinite([u, v]).all():
        return None
    h, w = depth_m.shape
    cx, cy = int(round(u)), int(round(v))
    radius = max(0, int(radius_px))
    x0, x1 = max(0, cx - radius), min(w, cx + radius + 1)
    y0, y1 = max(0, cy - radius), min(h, cy + radius + 1)
    if x0 >= x1 or y0 >= y1:
        return None
    values = np.asarray(depth_m[y0:y1, x0:x1], dtype=float).reshape(-1)
    valid = values[np.isfinite(values) & (values >= min_valid_m) & (values <= max_valid_m)]
    return float(np.median(valid)) if valid.size else None


def depth_clearance_in_roi(
    depth_m: np.ndarray | None,
    roi_norm: list[float] | tuple[float, float, float, float],
    percentile: float = 5.0,
    min_valid_m: float = 0.10,
    max_valid_m: float = 10.0,
) -> float:
    """Robust near-depth percentile in normalized ``[x0,x1,y0,y1]`` ROI."""

    if depth_m is None or depth_m.ndim != 2:
        return float("inf")
    x0n, x1n, y0n, y1n = [float(v) for v in roi_norm]
    h, w = depth_m.shape
    x0 = int(np.clip(round(x0n * w), 0, w))
    x1 = int(np.clip(round(x1n * w), 0, w))
    y0 = int(np.clip(round(y0n * h), 0, h))
    y1 = int(np.clip(round(y1n * h), 0, h))
    if x0 >= x1 or y0 >= y1:
        raise ValueError("camera.depth.obstacle_roi must be [x0,x1,y0,y1] with increasing bounds")
    values = np.asarray(depth_m[y0:y1, x0:x1], dtype=float).reshape(-1)
    valid = values[np.isfinite(values) & (values >= min_valid_m) & (values <= max_valid_m)]
    if valid.size < 20:
        return float("inf")
    return float(np.percentile(valid, float(np.clip(percentile, 0.0, 100.0))))


def depth_colormap(depth_m: np.ndarray, max_depth_m: float = 4.0) -> np.ndarray:
    """Generate a BGR debug image without changing metric depth data."""

    try:
        import cv2
    except ImportError as exc:  # pragma: no cover
        raise ImportError("OpenCV is required for the depth preview") from exc
    clipped = np.clip(np.asarray(depth_m, dtype=float), 0.0, max_depth_m)
    gray = np.uint8(255.0 * (1.0 - clipped / max_depth_m))
    color = cv2.applyColorMap(gray, cv2.COLORMAP_TURBO)
    color[~np.isfinite(depth_m) | (depth_m <= 0.0)] = 0
    return color
