"""Per-AMR Camera Docking model/camera profile support.

Profiles live in each AMR's existing runtime directory, so fleet members remain
isolated by the same vehicle-IP binding used by the WebUI and adapter runtime.
A saved SEER ``.model`` file may be attached to a profile.  When present, the
model file is hash-checked and parsed fresh when a docking run starts; the file,
not editable browser fields, is authoritative for robot geometry/drive values.
"""
from __future__ import annotations

import copy
import hashlib
import json
import math
import os
import re
import time
from pathlib import Path
from typing import Any, Mapping, Sequence

from .runtime_mailbox import atomic_write_json, read_json_snapshot

PROFILE_FILE_NAME = "seer-docking-profile.json"
MODEL_FILE_NAME = "seer-docking-model.model"
PROFILE_SCHEMA = 1
MAX_MODEL_FILE_BYTES = 2 * 1024 * 1024
MODEL_UPLOAD_CHUNK_BYTES = 24 * 1024

_MODEL_FLOAT_BOUNDS: dict[str, tuple[float, float]] = {
    "chassis_head_m": (0.05, 5.0),
    "chassis_tail_m": (0.05, 5.0),
    "chassis_width_m": (0.05, 5.0),
    "rotation_center_x_m": (-5.0, 5.0),
    "rotation_center_y_m": (-5.0, 5.0),
    "wheel_radius_m": (0.01, 1.0),
    "track_width_m": (0.05, 5.0),
    "reduction_ratio": (0.1, 500.0),
}
_MODEL_SHA_RE = re.compile(r"^[0-9a-f]{64}$")


def docking_profile_path(runtime_dir: Path) -> Path:
    return Path(runtime_dir) / PROFILE_FILE_NAME


def docking_model_path(runtime_dir: Path) -> Path:
    return Path(runtime_dir) / MODEL_FILE_NAME


def _clean_text(value: Any, *, field: str, maximum: int = 256) -> str:
    text = str(value or "").strip()
    if len(text) > maximum:
        raise ValueError(f"{field} is too long")
    if any(ord(ch) < 32 for ch in text):
        raise ValueError(f"{field} contains control characters")
    return text


def _safe_model_filename(value: Any) -> str:
    name = _clean_text(value, field="robot_model.model_file_name", maximum=255)
    if not name:
        return ""
    if Path(name).name != name or not name.lower().endswith(".model"):
        raise ValueError("robot_model.model_file_name must be a .model basename")
    return name


def _bounded_float(value: Any, *, field: str, lower: float, upper: float) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{field} must be a number") from exc
    if not math.isfinite(number):
        raise ValueError(f"{field} must be finite")
    if number < lower or number > upper:
        raise ValueError(f"{field} must be between {lower:g} and {upper:g}")
    return number


def _bounded_int(value: Any, *, field: str, lower: int, upper: int) -> int:
    try:
        number = int(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{field} must be an integer") from exc
    if number < lower or number > upper:
        raise ValueError(f"{field} must be between {lower} and {upper}")
    return number


def _bounded_bool(value: Any, *, field: str) -> bool:
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)) and value in (0, 1):
        return bool(value)
    text = str(value or "").strip().lower()
    if text in {"1", "true", "yes", "on", "enabled"}:
        return True
    if text in {"0", "false", "no", "off", "disabled"}:
        return False
    raise ValueError(f"{field} must be true or false")


def _parameter_value(param: Mapping[str, Any], *, field: str) -> Any:
    for key in ("doubleValue", "uint32Value", "int32Value", "stringValue", "boolValue"):
        if key in param:
            return param[key]
    raise ValueError(f"{field} has no value")


def _parameter_map(params: Any) -> dict[str, Mapping[str, Any]]:
    if not isinstance(params, Sequence) or isinstance(params, (str, bytes, bytearray)):
        return {}
    output: dict[str, Mapping[str, Any]] = {}
    for item in params:
        if isinstance(item, Mapping):
            key = str(item.get("key", "") or "").strip()
            if key:
                output[key] = item
    return output


def _device_param(device: Mapping[str, Any], key: str) -> Mapping[str, Any]:
    for item in device.get("deviceParams", []) if isinstance(device.get("deviceParams", []), list) else []:
        if isinstance(item, Mapping) and str(item.get("key", "") or "") == key:
            return item
    raise ValueError(f"SEER model is missing {key!r} device parameter")


def _array_params(device: Mapping[str, Any], key: str) -> dict[str, Mapping[str, Any]]:
    item = _device_param(device, key)
    raw = item.get("arrayParam", {})
    if not isinstance(raw, Mapping):
        raise ValueError(f"SEER model parameter {key!r} is not an arrayParam")
    return _parameter_map(raw.get("params", []))


def _active_combo_params(device: Mapping[str, Any], key: str) -> tuple[str, dict[str, Mapping[str, Any]]]:
    item = _device_param(device, key)
    combo = item.get("comboParam", {})
    if not isinstance(combo, Mapping):
        raise ValueError(f"SEER model parameter {key!r} is not a comboParam")
    child_key = str(combo.get("childKey", "") or "").strip()
    children = combo.get("childParams", [])
    if not isinstance(children, list):
        children = []
    child = next(
        (entry for entry in children if isinstance(entry, Mapping) and str(entry.get("key", "") or "") == child_key),
        None,
    )
    if child is None:
        raise ValueError(f"SEER model combo {key!r} has no active child {child_key!r}")
    return child_key, _parameter_map(child.get("params", []))


def _model_device_type(payload: Mapping[str, Any], type_name: str) -> Mapping[str, Any]:
    types = payload.get("deviceTypes", [])
    if not isinstance(types, list):
        raise ValueError("SEER model deviceTypes must be an array")
    wanted = type_name.casefold()
    for item in types:
        if isinstance(item, Mapping) and str(item.get("name", "") or "").casefold() == wanted:
            return item
    raise ValueError(f"SEER model is missing device type {type_name!r}")


def _enabled_devices(device_type: Mapping[str, Any]) -> list[Mapping[str, Any]]:
    devices = device_type.get("devices", [])
    if not isinstance(devices, list):
        return []
    result = [d for d in devices if isinstance(d, Mapping) and bool(d.get("isEnabled", False))]
    return result or [d for d in devices if isinstance(d, Mapping)]


def _consistent_numeric(values: list[float], *, field: str, rel_tol: float = 1e-6, abs_tol: float = 1e-9) -> float:
    if not values:
        raise ValueError(f"SEER model is missing {field}")
    first = float(values[0])
    if any(not math.isclose(first, float(value), rel_tol=rel_tol, abs_tol=abs_tol) for value in values[1:]):
        raise ValueError(f"SEER model has inconsistent {field} values: {values}")
    return first


def parse_seer_model_bytes(data: bytes, *, source_name: str = "uploaded.model") -> dict[str, Any]:
    """Parse a SEER ``.model`` JSON file into the docking robot-model fields.

    Automatic import is deliberately conservative.  The docking controller is
    built around a rectangular differential-drive footprint.  Non-rectangle or
    rotated shape frames, missing drive-wheel parameters, and inconsistent left
    / right wheel data are rejected rather than guessed.

    ``shape2chassis`` is interpreted as the SEER shape->chassis transform.  For
    zero shape-frame rotation, the chassis/rotation origin expressed in the
    shape frame is therefore ``(-shape2chassis_x, -shape2chassis_y)``.  Older
    SEER model schemas may omit all three ``shape2chassis_*`` fields; when all
    three are absent the parser treats the transform as identity.  A partial
    transform is rejected.  The returned front/rear distances are measured from
    the actual chassis origin.
    """

    raw = bytes(data)
    if not raw:
        raise ValueError("SEER .model file is empty")
    if len(raw) > MAX_MODEL_FILE_BYTES:
        raise ValueError(f"SEER .model file exceeds {MAX_MODEL_FILE_BYTES} bytes")
    try:
        payload = json.loads(raw.decode("utf-8-sig"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise ValueError(f"SEER .model must be UTF-8 JSON: {exc}") from exc
    if not isinstance(payload, Mapping):
        raise ValueError("SEER .model root must be an object")

    model_name = _clean_text(payload.get("model", ""), field="model", maximum=128)
    if not model_name:
        raise ValueError("SEER .model is missing model name")

    chassis_type = _model_device_type(payload, "chassis")
    chassis_devices = _enabled_devices(chassis_type)
    if not chassis_devices:
        raise ValueError("SEER .model has no chassis device")
    chassis = chassis_devices[0]
    chassis_mode, _mode_params = _active_combo_params(chassis, "mode")
    if chassis_mode.casefold() != "differential":
        raise ValueError(
            f"automatic docking import supports differential chassis mode; got {chassis_mode!r}"
        )
    basic = _array_params(chassis, "basic")
    shape_keys = ("shape2chassis_x", "shape2chassis_y", "shape2chassis_theta")
    shape_key_presence = tuple(key in basic for key in shape_keys)
    if not any(shape_key_presence):
        # Older SEER model files (for example AMB-300XS) omit the whole
        # shape->chassis transform.  In that legacy schema the rectangle is
        # already expressed in the chassis/base frame, so the only safe
        # interpretation is the identity transform.  Never apply this fallback
        # to a partially specified transform: partial data is ambiguous.
        shape_to_chassis_x = 0.0
        shape_to_chassis_y = 0.0
        shape_to_chassis_theta = 0.0
    elif all(shape_key_presence):
        shape_to_chassis_x = float(_parameter_value(basic["shape2chassis_x"], field="shape2chassis_x"))
        shape_to_chassis_y = float(_parameter_value(basic["shape2chassis_y"], field="shape2chassis_y"))
        shape_to_chassis_theta = float(_parameter_value(basic["shape2chassis_theta"], field="shape2chassis_theta"))
    else:
        present = [key for key, exists in zip(shape_keys, shape_key_presence) if exists]
        missing = [key for key, exists in zip(shape_keys, shape_key_presence) if not exists]
        raise ValueError(
            "SEER model has partial shape2chassis transform; "
            f"present={present}, missing={missing}"
        )
    if not all(math.isfinite(v) for v in (shape_to_chassis_x, shape_to_chassis_y, shape_to_chassis_theta)):
        raise ValueError("SEER model shape2chassis values must be finite")
    if abs(shape_to_chassis_theta) > 1e-6:
        raise ValueError(
            f"automatic docking import requires shape2chassis_theta=0 deg; got {shape_to_chassis_theta:g}"
        )

    shape_kind, shape = _active_combo_params(chassis, "shape")
    if shape_kind.casefold() != "rectangle":
        raise ValueError(f"automatic docking import supports rectangle chassis shape; got {shape_kind!r}")
    try:
        shape_width = float(_parameter_value(shape["width"], field="shape.width"))
        shape_head = float(_parameter_value(shape["head"], field="shape.head"))
        shape_tail = float(_parameter_value(shape["tail"], field="shape.tail"))
    except KeyError as exc:
        raise ValueError(f"SEER rectangle shape parameter missing: {exc.args[0]}") from exc

    rotation_center_x = -shape_to_chassis_x
    rotation_center_y = -shape_to_chassis_y
    chassis_head = shape_head - rotation_center_x
    chassis_tail = shape_tail + rotation_center_x

    motor_type = _model_device_type(payload, "motor")
    motors = []
    for device in _enabled_devices(motor_type):
        try:
            function, walk = _active_combo_params(device, "func")
        except ValueError:
            continue
        if function.casefold() != "walk":
            continue
        motor_basic = _array_params(device, "basic")
        try:
            y = float(_parameter_value(motor_basic["y"], field="motor.y"))
            max_rpm = float(_parameter_value(motor_basic["maxRPM"], field="motor.maxRPM"))
            wheel_radius = float(_parameter_value(walk["wheelRadius"], field="motor.walk.wheelRadius"))
            reduction_ratio = float(_parameter_value(walk["reductionRatio"], field="motor.walk.reductionRatio"))
        except KeyError as exc:
            raise ValueError(f"SEER walk motor parameter missing: {exc.args[0]}") from exc
        if not all(math.isfinite(v) for v in (y, max_rpm, wheel_radius, reduction_ratio)):
            raise ValueError("SEER walk motor parameters must be finite")
        motors.append((y, wheel_radius, reduction_ratio, max_rpm))
    if len(motors) < 2:
        raise ValueError("automatic docking import requires at least two enabled walk motors")

    ys = [item[0] for item in motors]
    track_width = max(ys) - min(ys)
    wheel_radius = _consistent_numeric([item[1] for item in motors], field="walk-motor wheelRadius")
    reduction_ratio = _consistent_numeric([item[2] for item in motors], field="walk-motor reductionRatio")
    max_rpm_f = _consistent_numeric([item[3] for item in motors], field="walk-motor maxRPM")
    if not float(max_rpm_f).is_integer():
        raise ValueError(f"SEER model maxRPM must be an integer; got {max_rpm_f}")

    source_basename = _safe_model_filename(Path(str(source_name or "uploaded.model")).name)
    normalized = {
        "name": model_name,
        "geometry_source": f"uploaded:{source_basename}",
        "chassis_head_m": _bounded_float(chassis_head, field="robot_model.chassis_head_m", lower=0.05, upper=5.0),
        "chassis_tail_m": _bounded_float(chassis_tail, field="robot_model.chassis_tail_m", lower=0.05, upper=5.0),
        "chassis_width_m": _bounded_float(shape_width, field="robot_model.chassis_width_m", lower=0.05, upper=5.0),
        "rotation_center_x_m": _bounded_float(rotation_center_x, field="robot_model.rotation_center_x_m", lower=-5.0, upper=5.0),
        "rotation_center_y_m": _bounded_float(rotation_center_y, field="robot_model.rotation_center_y_m", lower=-5.0, upper=5.0),
        "wheel_radius_m": _bounded_float(wheel_radius, field="robot_model.wheel_radius_m", lower=0.01, upper=1.0),
        "track_width_m": _bounded_float(track_width, field="robot_model.track_width_m", lower=0.05, upper=5.0),
        "reduction_ratio": _bounded_float(reduction_ratio, field="robot_model.reduction_ratio", lower=0.1, upper=500.0),
        "motor_max_rpm": _bounded_int(int(max_rpm_f), field="robot_model.motor_max_rpm", lower=1, upper=100000),
        "model_file_name": source_basename,
        "model_file_sha256": hashlib.sha256(raw).hexdigest(),
        "model_file_size_bytes": len(raw),
        "shape2chassis_x_m": shape_to_chassis_x,
        "shape2chassis_y_m": shape_to_chassis_y,
        "shape2chassis_theta_deg": shape_to_chassis_theta,
    }
    return normalized


def save_docking_model_file(path: Path, data: bytes) -> None:
    raw = bytes(data)
    if not raw or len(raw) > MAX_MODEL_FILE_BYTES:
        raise ValueError("invalid SEER .model file size")
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + f".tmp-{os.getpid()}-{time.time_ns()}")
    try:
        with tmp.open("wb") as handle:
            handle.write(raw)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(tmp, path)
    finally:
        try:
            if tmp.exists():
                tmp.unlink()
        except OSError:
            pass


def validate_docking_profile(
    payload: Mapping[str, Any],
    *,
    expected_robot_ip: str | None = None,
) -> dict[str, Any]:
    """Return a normalized profile or raise ValueError.

    The stored robot_ip is a routing guard. A profile from one AMR must never be
    silently consumed by another AMR, even if files are accidentally copied.
    """

    if not isinstance(payload, Mapping):
        raise ValueError("docking profile must be an object")
    schema = _bounded_int(payload.get("schema", PROFILE_SCHEMA), field="schema", lower=1, upper=1)
    robot_ip = _clean_text(payload.get("robot_ip", ""), field="robot_ip", maximum=128)
    expected = str(expected_robot_ip or "").strip()
    if expected and robot_ip and robot_ip != expected:
        raise ValueError(f"docking profile robot_ip mismatch: {robot_ip} != {expected}")
    if expected and not robot_ip:
        robot_ip = expected
    if not robot_ip:
        raise ValueError("robot_ip is required")

    model_raw = payload.get("robot_model", {})
    if not isinstance(model_raw, Mapping):
        raise ValueError("robot_model must be an object")
    model: dict[str, Any] = {
        "name": _clean_text(model_raw.get("name", ""), field="robot_model.name", maximum=128),
        "geometry_source": _clean_text(
            model_raw.get("geometry_source", "WebUI per-IP profile"),
            field="robot_model.geometry_source",
            maximum=256,
        ),
    }
    for field, (lower, upper) in _MODEL_FLOAT_BOUNDS.items():
        model[field] = _bounded_float(
            model_raw.get(field), field=f"robot_model.{field}", lower=lower, upper=upper
        )
    model["motor_max_rpm"] = _bounded_int(
        model_raw.get("motor_max_rpm"), field="robot_model.motor_max_rpm", lower=1, upper=100000
    )

    model_file_name = _safe_model_filename(model_raw.get("model_file_name", ""))
    model_file_sha = _clean_text(
        model_raw.get("model_file_sha256", ""), field="robot_model.model_file_sha256", maximum=64
    ).lower()
    model_file_size_raw = model_raw.get("model_file_size_bytes")
    if model_file_name or model_file_sha or model_file_size_raw not in (None, ""):
        if not model_file_name:
            raise ValueError("robot_model.model_file_name is required with uploaded model metadata")
        if not _MODEL_SHA_RE.fullmatch(model_file_sha):
            raise ValueError("robot_model.model_file_sha256 must be 64 lowercase hex characters")
        model["model_file_name"] = model_file_name
        model["model_file_sha256"] = model_file_sha
        model["model_file_size_bytes"] = _bounded_int(
            model_file_size_raw,
            field="robot_model.model_file_size_bytes",
            lower=1,
            upper=MAX_MODEL_FILE_BYTES,
        )
        for field in ("shape2chassis_x_m", "shape2chassis_y_m"):
            if model_raw.get(field) is not None:
                model[field] = _bounded_float(
                    model_raw.get(field), field=f"robot_model.{field}", lower=-5.0, upper=5.0
                )
        if model_raw.get("shape2chassis_theta_deg") is not None:
            model["shape2chassis_theta_deg"] = _bounded_float(
                model_raw.get("shape2chassis_theta_deg"),
                field="robot_model.shape2chassis_theta_deg",
                lower=-360.0,
                upper=360.0,
            )

    camera_raw = payload.get("camera", {})
    if not isinstance(camera_raw, Mapping):
        raise ValueError("camera must be an object")
    camera_rotation_deg = _bounded_int(
        camera_raw.get("rotation_deg", 0),
        field="camera.rotation_deg",
        lower=0,
        upper=359,
    )
    if camera_rotation_deg not in {0, 90, 180, 270}:
        raise ValueError("camera.rotation_deg must be one of 0, 90, 180, 270")
    camera = {
        "serial": _clean_text(camera_raw.get("serial", ""), field="camera.serial", maximum=128),
        "rotation_deg": camera_rotation_deg,
    }

    mount_raw = payload.get("camera_mount", {})
    if not isinstance(mount_raw, Mapping):
        raise ValueError("camera_mount must be an object")
    xyz_raw = mount_raw.get("xyz_m")
    rpy_raw = mount_raw.get("rpy_deg")
    if not isinstance(xyz_raw, (list, tuple)) or len(xyz_raw) != 3:
        raise ValueError("camera_mount.xyz_m must contain exactly 3 values")
    if not isinstance(rpy_raw, (list, tuple)) or len(rpy_raw) != 3:
        raise ValueError("camera_mount.rpy_deg must contain exactly 3 values")
    xyz = [
        _bounded_float(value, field=f"camera_mount.xyz_m[{index}]", lower=-5.0, upper=5.0)
        for index, value in enumerate(xyz_raw)
    ]
    rpy = [
        _bounded_float(value, field=f"camera_mount.rpy_deg[{index}]", lower=-180.0, upper=180.0)
        for index, value in enumerate(rpy_raw)
    ]

    limits_raw = payload.get("docking_limits", {})
    if not isinstance(limits_raw, Mapping):
        raise ValueError("docking_limits must be an object")
    final_base_wall_distance_m = _bounded_float(
        limits_raw.get("final_base_wall_distance_m", 0.72),
        field="docking_limits.final_base_wall_distance_m",
        lower=0.20,
        upper=3.0,
    )
    straight_only_entry_gate_enabled = _bounded_bool(
        limits_raw.get("straight_only_entry_gate_enabled", True),
        field="docking_limits.straight_only_entry_gate_enabled",
    )
    default_entry_gate_m = max(1.20, final_base_wall_distance_m + 0.30)
    straight_only_entry_wall_distance_m = _bounded_float(
        limits_raw.get("straight_only_entry_wall_distance_m", default_entry_gate_m),
        field="docking_limits.straight_only_entry_wall_distance_m",
        lower=0.25,
        upper=5.0,
    )
    if (
        straight_only_entry_gate_enabled
        and straight_only_entry_wall_distance_m < final_base_wall_distance_m + 0.05
    ):
        raise ValueError(
            "docking_limits.straight_only_entry_wall_distance_m must be at least "
            "0.05 m farther from the wall than final_base_wall_distance_m"
        )

    normalized: dict[str, Any] = {
        "schema": schema,
        "robot_ip": robot_ip,
        "robot_model": model,
        "camera": camera,
        "camera_mount": {
            "xyz_m": xyz,
            "rpy_deg": rpy,
            "meaning": "base rotation centre -> camera optical centre; base axes x-forward y-left z-up",
        },
        "docking_limits": {
            "final_base_wall_distance_m": final_base_wall_distance_m,
            "straight_only_entry_gate_enabled": straight_only_entry_gate_enabled,
            "straight_only_entry_wall_distance_m": straight_only_entry_wall_distance_m,
            "meaning": "rotation-centre-to-wall distances for final stop and configurable straight-only entry gate",
        },
    }
    if payload.get("updated_at") is not None:
        normalized["updated_at"] = _bounded_float(
            payload.get("updated_at"), field="updated_at", lower=0.0, upper=1.0e12
        )
    updated_by = _clean_text(payload.get("updated_by", ""), field="updated_by", maximum=128)
    if updated_by:
        normalized["updated_by"] = updated_by
    return normalized


def profile_from_base_config(base_cfg: Mapping[str, Any], *, robot_ip: str) -> dict[str, Any]:
    """Build an editable profile initialized from docking.json defaults."""

    model_raw = base_cfg.get("robot_model", {})
    camera_raw = base_cfg.get("camera", {})
    mount_raw = base_cfg.get("camera_mount", {})
    visual_raw = base_cfg.get("visual_servo", {})
    if not isinstance(model_raw, Mapping):
        model_raw = {}
    if not isinstance(camera_raw, Mapping):
        camera_raw = {}
    if not isinstance(mount_raw, Mapping):
        mount_raw = {}
    if not isinstance(visual_raw, Mapping):
        visual_raw = {}
    xyz = list(mount_raw.get("xyz_m", (0.0, 0.0, 0.0)))
    rpy = list(mount_raw.get("rpy_deg", (0.0, 0.0, 0.0)))
    while len(xyz) < 3:
        xyz.append(0.0)
    while len(rpy) < 3:
        rpy.append(0.0)
    raw = {
        "schema": PROFILE_SCHEMA,
        "robot_ip": str(robot_ip or "").strip(),
        "robot_model": {
            "name": model_raw.get("name", ""),
            "geometry_source": model_raw.get("geometry_source", "docking.json"),
            "chassis_head_m": model_raw.get("chassis_head_m", 0.4791),
            "chassis_tail_m": model_raw.get("chassis_tail_m", 0.4791),
            "chassis_width_m": model_raw.get("chassis_width_m", 0.593),
            "rotation_center_x_m": model_raw.get("rotation_center_x_m", 0.0),
            "rotation_center_y_m": model_raw.get("rotation_center_y_m", 0.0),
            "wheel_radius_m": model_raw.get("wheel_radius_m", 0.075),
            "track_width_m": model_raw.get("track_width_m", 0.469),
            "reduction_ratio": model_raw.get("reduction_ratio", 15.0),
            "motor_max_rpm": model_raw.get("motor_max_rpm", 3000),
        },
        "camera": {
            "serial": camera_raw.get("serial", ""),
            "rotation_deg": camera_raw.get("rotation_deg", 0),
        },
        "camera_mount": {"xyz_m": xyz[:3], "rpy_deg": rpy[:3]},
        "docking_limits": {
            "final_base_wall_distance_m": visual_raw.get("final_base_wall_distance_m", 0.72),
            "straight_only_entry_gate_enabled": visual_raw.get("straight_only_entry_gate_enabled", True),
            "straight_only_entry_wall_distance_m": visual_raw.get("straight_only_entry_wall_distance_m", 1.20),
        },
    }
    return validate_docking_profile(raw, expected_robot_ip=str(robot_ip or "").strip())


def load_docking_profile(
    path: Path,
    *,
    expected_robot_ip: str,
) -> dict[str, Any] | None:
    path = Path(path)
    if not path.is_file():
        return None
    payload = read_json_snapshot(path, retries=3, retry_delay_s=0.001)
    return validate_docking_profile(payload, expected_robot_ip=expected_robot_ip)


def save_docking_profile(
    path: Path,
    payload: Mapping[str, Any],
    *,
    expected_robot_ip: str,
    updated_by: str = "",
) -> dict[str, Any]:
    normalized = validate_docking_profile(payload, expected_robot_ip=expected_robot_ip)
    normalized["updated_at"] = time.time()
    actor = _clean_text(updated_by, field="updated_by", maximum=128)
    if actor:
        normalized["updated_by"] = actor
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    atomic_write_json(path, normalized, timeout_s=0.50)
    return normalized


def profile_with_model_file(profile: Mapping[str, Any], *, profile_path: Path) -> dict[str, Any]:
    """Return a profile whose uploaded model fields were re-read from disk.

    If uploaded-model metadata exists, a missing/tampered/unparseable file is a
    hard error.  This keeps PREVIEW/LIVE fail-closed and makes the saved .model
    file the actual per-IP geometry source of truth.
    """

    normalized = validate_docking_profile(
        profile, expected_robot_ip=str(profile.get("robot_ip", "") or "")
    )
    model = normalized.get("robot_model", {})
    if not isinstance(model, Mapping) or not model.get("model_file_sha256"):
        return normalized
    model_path = docking_model_path(Path(profile_path).parent)
    try:
        raw = model_path.read_bytes()
    except OSError as exc:
        raise ValueError(f"uploaded SEER model file unavailable: {model_path.name}: {exc}") from exc
    if len(raw) != int(model.get("model_file_size_bytes", -1)):
        raise ValueError("uploaded SEER model file size does not match profile metadata")
    digest = hashlib.sha256(raw).hexdigest()
    if not hmac_compare_hex(digest, str(model.get("model_file_sha256", "") or "")):
        raise ValueError("uploaded SEER model file SHA-256 does not match profile metadata")
    parsed = parse_seer_model_bytes(raw, source_name=str(model.get("model_file_name", "uploaded.model") or "uploaded.model"))
    output = copy.deepcopy(normalized)
    output["robot_model"].update(parsed)
    return validate_docking_profile(output, expected_robot_ip=normalized["robot_ip"])


def hmac_compare_hex(left: str, right: str) -> bool:
    # Avoid importing hmac in callers while still keeping digest comparison
    # timing-independent enough for metadata integrity checks.
    import hmac

    return hmac.compare_digest(str(left).encode("ascii", "ignore"), str(right).encode("ascii", "ignore"))


def merge_docking_profile(base_cfg: Mapping[str, Any], profile: Mapping[str, Any] | None) -> dict[str, Any]:
    """Merge only the explicitly supported per-IP fields into a config copy."""

    merged: dict[str, Any] = copy.deepcopy(dict(base_cfg))
    if profile is None:
        return merged
    normalized = validate_docking_profile(profile, expected_robot_ip=str(profile.get("robot_ip", "") or ""))

    model = dict(merged.get("robot_model", {})) if isinstance(merged.get("robot_model", {}), Mapping) else {}
    model.update(normalized["robot_model"])
    merged["robot_model"] = model

    camera = dict(merged.get("camera", {})) if isinstance(merged.get("camera", {}), Mapping) else {}
    camera["serial"] = normalized["camera"]["serial"]
    camera["rotation_deg"] = normalized["camera"]["rotation_deg"]
    merged["camera"] = camera

    mount = dict(merged.get("camera_mount", {})) if isinstance(merged.get("camera_mount", {}), Mapping) else {}
    mount.update(normalized["camera_mount"])
    merged["camera_mount"] = mount

    visual = dict(merged.get("visual_servo", {})) if isinstance(merged.get("visual_servo", {}), Mapping) else {}
    visual["final_base_wall_distance_m"] = normalized["docking_limits"]["final_base_wall_distance_m"]
    visual["straight_only_entry_gate_enabled"] = normalized["docking_limits"]["straight_only_entry_gate_enabled"]
    visual["straight_only_entry_wall_distance_m"] = normalized["docking_limits"]["straight_only_entry_wall_distance_m"]
    merged["visual_servo"] = visual
    return merged


def load_effective_docking_config(
    base_cfg: Mapping[str, Any],
    *,
    robot_ip: str,
    profile_path: Path,
) -> tuple[dict[str, Any], dict[str, Any] | None]:
    profile = load_docking_profile(profile_path, expected_robot_ip=str(robot_ip or "").strip())
    if profile is not None:
        profile = profile_with_model_file(profile, profile_path=Path(profile_path))
    return merge_docking_profile(base_cfg, profile), profile
