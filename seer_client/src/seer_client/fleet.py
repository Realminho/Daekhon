"""SEER-only fleet configuration for the drop-in multi-AMR WebUI."""

from __future__ import annotations

import math
import re
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence, Tuple, Union

try:
    import tomllib
except ModuleNotFoundError:  # Python < 3.11
    import tomli as tomllib  # pyright: ignore[reportMissingImports]


_SAFE_ID = re.compile(r"^[A-Za-z0-9._-]+$")


def _charger_ip(value: object) -> str:
    """A charger must have its own explicit IPv4 address; never inherit AMR IP."""
    import ipaddress
    ip = str(value or "").strip()
    if not ip:
        return ""
    try:
        return str(ipaddress.IPv4Address(ip))
    except ipaddress.AddressValueError as exc:
        raise SeerFleetError("충전기 IP는 유효한 IPv4 주소여야 합니다") from exc

_ALLOWED_KEYS = frozenset(
    {
        "id",
        "vehicle_ip",
        "simulator",
        "x",
        "y",
        "theta",
        "battery",
        "charging",
        "state_port",
        "control_port",
        "task_port",
        "config_port",
        "other_port",
        "motor_names",
        "mqtt_host",
        "mqtt_port",
        "auto_start",
        "auto_charge_enabled",
        "charger_auto_restore_enabled",
        "charger_ip",
        "auto_charge_mode",
        "dock_charge_landmark",
        "dock_charge_mode",
        "post_charge_push_distance_mm",
        "post_charge_push_speed_mps",
        "post_charge_target_dz_mm",
        "charge_cp",
        "low_soc",
        "high_soc",
        "charge_do",
        "docked_signal_do",
        "poll_interval_sec",
        "dock_confirm_count",
        "reconnect_delay_sec",
        "terminal_status_timeout_sec",
        "dock_position_tolerance_mm",
        "dock_angle_tolerance_deg",
        "dock_release_position_tolerance_mm",
        "dock_release_angle_tolerance_deg",
        "post_push_enabled",
        "post_push_sql_enabled",
        "post_push_path_nav_enabled",
        "post_push_distance_mm",
        "post_push_speed_mps",
    }
)


class SeerFleetError(ValueError):
    """Raised when a SEER fleet TOML file is missing or invalid."""


def _port(value: Any, *, name: str, default: int) -> int:
    if value is None:
        return default
    if isinstance(value, bool):
        raise SeerFleetError(f"{name} must be an integer TCP port")
    try:
        parsed = int(value)
    except (TypeError, ValueError) as exc:
        raise SeerFleetError(f"{name} must be an integer TCP port") from exc
    if not 1 <= parsed <= 65535:
        raise SeerFleetError(f"{name} must be between 1 and 65535")
    return parsed


def _number(value: Any, *, name: str, default: float) -> float:
    if value is None:
        return default
    if isinstance(value, bool):
        raise SeerFleetError(f"{name} must be numeric")
    try:
        return float(value)
    except (TypeError, ValueError) as exc:
        raise SeerFleetError(f"{name} must be numeric") from exc


def _integer(value: Any, *, name: str, default: int) -> int:
    if value is None:
        return default
    if isinstance(value, bool):
        raise SeerFleetError(f"{name} must be an integer")
    try:
        parsed = int(value)
    except (TypeError, ValueError) as exc:
        raise SeerFleetError(f"{name} must be an integer") from exc
    return parsed


def _boolean(value: Any, *, name: str, default: bool) -> bool:
    if value is None:
        return default
    if not isinstance(value, bool):
        raise SeerFleetError(f"{name} must be true or false")
    return value


def _motor_names(value: Any) -> str:
    if value is None:
        return ""
    if isinstance(value, str):
        return ",".join(item.strip() for item in value.split(",") if item.strip())
    if isinstance(value, list) and all(isinstance(item, str) for item in value):
        return ",".join(item.strip() for item in value if item.strip())
    raise SeerFleetError("motor_names must be a string or an array of strings")


@dataclass(frozen=True)
class SeerRobotConfig:
    """Validated settings for one real or simulated SEER AMR."""

    serial: str
    vehicle_ip: str = ""
    simulator: bool = False
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0
    battery: float = 70.0
    charging: bool = False
    state_port: int = 19204
    control_port: int = 19205
    task_port: int = 19206
    config_port: int = 19207
    other_port: int = 19210
    motor_names: str = ""
    mqtt_host: Optional[str] = None
    mqtt_port: Optional[int] = None
    auto_start: bool = True
    auto_charge_enabled: bool = False
    charger_auto_restore_enabled: bool = False
    charger_ip: str = ""
    auto_charge_mode: str = "classic"
    dock_charge_landmark: str = "LM1"
    dock_charge_mode: str = "marker"
    post_charge_push_distance_mm: float = 2.0
    post_charge_push_speed_mps: float = 0.02
    post_charge_target_dz_mm: float = -19.5
    charge_cp: str = "CP1"
    low_soc: float = 70.0
    high_soc: float = 80.0
    charge_do: int = 2
    docked_signal_do: int = 5
    poll_interval_sec: float = 0.5
    dock_confirm_count: int = 3
    reconnect_delay_sec: float = 3.0
    terminal_status_timeout_sec: float = 3.0
    dock_position_tolerance_mm: float = 3.0
    dock_angle_tolerance_deg: float = 0.3
    dock_release_position_tolerance_mm: float = 15.0
    dock_release_angle_tolerance_deg: float = 1.0
    # Shared CP final-push distance/speed with per-command-source enable flags.
    # post_push_enabled is retained as the Auto Charge enable flag for backwards compatibility.
    post_push_enabled: bool = False
    post_push_sql_enabled: bool = False
    post_push_path_nav_enabled: bool = False
    post_push_distance_mm: float = 20.0
    post_push_speed_mps: float = 0.02

    @property
    def key(self) -> str:
        return f"seer:{self.serial}"

    def with_global_mqtt(
        self, host: Optional[str], port: Optional[int]
    ) -> "SeerRobotConfig":
        return replace(
            self,
            mqtt_host=self.mqtt_host if self.mqtt_host is not None else host,
            mqtt_port=self.mqtt_port if self.mqtt_port is not None else port,
        )

    @classmethod
    def from_mapping(
        cls, raw: Mapping[str, Any], *, index: int = 0
    ) -> "SeerRobotConfig":
        unknown = set(raw) - _ALLOWED_KEYS
        if unknown:
            names = ", ".join(sorted(unknown))
            raise SeerFleetError(f"robot #{index + 1} has unknown keys: {names}")

        serial = str(raw.get("id") or "").strip()
        if not serial:
            raise SeerFleetError(f"robot #{index + 1} has no id")
        if not _SAFE_ID.fullmatch(serial):
            raise SeerFleetError(
                f"robot id {serial!r} may contain only A-Z, a-z, 0-9, '.', '_' and '-'"
            )

        simulator = _boolean(
            raw.get("simulator"), name=f"{serial}.simulator", default=False
        )
        vehicle_ip = str(raw.get("vehicle_ip") or "").strip()
        if not simulator and not vehicle_ip:
            raise SeerFleetError(
                f"{serial}.vehicle_ip is required when simulator=false"
            )

        battery = _number(
            raw.get("battery"), name=f"{serial}.battery", default=70.0
        )
        if not 0.0 <= battery <= 100.0:
            raise SeerFleetError(f"{serial}.battery must be between 0 and 100")

        mqtt_port = raw.get("mqtt_port")
        return cls(
            serial=serial,
            vehicle_ip=vehicle_ip,
            simulator=simulator,
            x=_number(raw.get("x"), name=f"{serial}.x", default=0.0),
            y=_number(raw.get("y"), name=f"{serial}.y", default=0.0),
            theta=_number(
                raw.get("theta"), name=f"{serial}.theta", default=0.0
            ),
            battery=battery,
            charging=_boolean(
                raw.get("charging"), name=f"{serial}.charging", default=False
            ),
            state_port=_port(
                raw.get("state_port"), name=f"{serial}.state_port", default=19204
            ),
            control_port=_port(
                raw.get("control_port"),
                name=f"{serial}.control_port",
                default=19205,
            ),
            task_port=_port(
                raw.get("task_port"), name=f"{serial}.task_port", default=19206
            ),
            config_port=_port(
                raw.get("config_port"), name=f"{serial}.config_port", default=19207
            ),
            other_port=_port(
                raw.get("other_port"), name=f"{serial}.other_port", default=19210
            ),
            motor_names=_motor_names(raw.get("motor_names")),
            mqtt_host=(
                str(raw["mqtt_host"]).strip()
                if raw.get("mqtt_host") is not None
                else None
            ),
            mqtt_port=(
                _port(mqtt_port, name=f"{serial}.mqtt_port", default=1883)
                if mqtt_port is not None
                else None
            ),
            auto_start=_boolean(
                raw.get("auto_start"), name=f"{serial}.auto_start", default=True
            ),
            charger_auto_restore_enabled=_boolean(raw.get("charger_auto_restore_enabled"), name=f"{serial}.charger_auto_restore_enabled", default=False),
            charger_ip=_charger_ip(raw.get("charger_ip", "")),
            auto_charge_enabled=_boolean(
                raw.get("auto_charge_enabled"),
                name=f"{serial}.auto_charge_enabled",
                default=False,
            ),
            auto_charge_mode=str(raw.get("auto_charge_mode") or "classic").strip().lower(),
            dock_charge_landmark=str(raw.get("dock_charge_landmark") or "LM1").strip(),
            dock_charge_mode=str(raw.get("dock_charge_mode") or "marker").strip().lower(),
            post_charge_push_distance_mm=_number(raw.get("post_charge_push_distance_mm"), name=f"{serial}.post_charge_push_distance_mm", default=2.0),
            post_charge_push_speed_mps=_number(raw.get("post_charge_push_speed_mps"), name=f"{serial}.post_charge_push_speed_mps", default=0.02),
            post_charge_target_dz_mm=_number(raw.get("post_charge_target_dz_mm"), name=f"{serial}.post_charge_target_dz_mm", default=-19.5),
            charge_cp=str(raw.get("charge_cp") or "CP1").strip(),
            low_soc=_number(raw.get("low_soc"), name=f"{serial}.low_soc", default=70.0),
            high_soc=_number(raw.get("high_soc"), name=f"{serial}.high_soc", default=80.0),
            charge_do=_integer(raw.get("charge_do"), name=f"{serial}.charge_do", default=2),
            docked_signal_do=_integer(
                raw.get("docked_signal_do"),
                name=f"{serial}.docked_signal_do",
                default=5,
            ),
            poll_interval_sec=_number(
                raw.get("poll_interval_sec"),
                name=f"{serial}.poll_interval_sec",
                default=0.5,
            ),
            dock_confirm_count=_integer(
                raw.get("dock_confirm_count"),
                name=f"{serial}.dock_confirm_count",
                default=3,
            ),
            reconnect_delay_sec=_number(
                raw.get("reconnect_delay_sec"),
                name=f"{serial}.reconnect_delay_sec",
                default=3.0,
            ),
            terminal_status_timeout_sec=_number(
                raw.get("terminal_status_timeout_sec"),
                name=f"{serial}.terminal_status_timeout_sec",
                default=3.0,
            ),
            dock_position_tolerance_mm=_number(
                raw.get("dock_position_tolerance_mm"),
                name=f"{serial}.dock_position_tolerance_mm",
                default=3.0,
            ),
            dock_angle_tolerance_deg=_number(
                raw.get("dock_angle_tolerance_deg"),
                name=f"{serial}.dock_angle_tolerance_deg",
                default=0.3,
            ),
            dock_release_position_tolerance_mm=_number(
                raw.get("dock_release_position_tolerance_mm"),
                name=f"{serial}.dock_release_position_tolerance_mm",
                default=15.0,
            ),
            dock_release_angle_tolerance_deg=_number(
                raw.get("dock_release_angle_tolerance_deg"),
                name=f"{serial}.dock_release_angle_tolerance_deg",
                default=1.0,
            ),
            post_push_enabled=_boolean(
                raw.get("post_push_enabled"),
                name=f"{serial}.post_push_enabled",
                default=False,
            ),
            post_push_sql_enabled=_boolean(
                raw.get("post_push_sql_enabled"),
                name=f"{serial}.post_push_sql_enabled",
                default=bool(raw.get("post_push_enabled", False)),
            ),
            post_push_path_nav_enabled=_boolean(
                raw.get("post_push_path_nav_enabled"),
                name=f"{serial}.post_push_path_nav_enabled",
                default=False,
            ),
            post_push_distance_mm=_number(
                raw.get("post_push_distance_mm"),
                name=f"{serial}.post_push_distance_mm",
                default=20.0,
            ),
            post_push_speed_mps=_number(
                raw.get("post_push_speed_mps"),
                name=f"{serial}.post_push_speed_mps",
                default=0.02,
            ),
        )


def validate_seer_fleet(
    robots: Sequence[SeerRobotConfig],
) -> Tuple[SeerRobotConfig, ...]:
    normalized = tuple(robots)
    if not normalized:
        raise SeerFleetError("SEER fleet must contain at least one [[robot]] entry")
    seen = set()
    for robot in normalized:
        if not _SAFE_ID.fullmatch(robot.serial):
            raise SeerFleetError(f"invalid robot id: {robot.serial!r}")
        if not robot.simulator and not robot.vehicle_ip.strip():
            raise SeerFleetError(
                f"{robot.serial}.vehicle_ip is required when simulator=false"
            )
        if not 0.0 <= float(robot.battery) <= 100.0:
            raise SeerFleetError(
                f"{robot.serial}.battery must be between 0 and 100"
            )
        if robot.auto_charge_mode not in {"classic", "dock_charge"}:
            raise SeerFleetError(f"{robot.serial}.auto_charge_mode must be classic or dock_charge")
        if robot.dock_charge_mode not in {"classic", "marker", "marker_charge_creep", "marker_pin_insert", "marker_two_stage", "marker_reapproach", "marker_heading_align"}:
            raise SeerFleetError(
                f"{robot.serial}.dock_charge_mode must be classic, marker or marker_charge_creep"
            )
        if not 0.0 <= float(robot.post_charge_push_distance_mm) <= 20.0:
            raise SeerFleetError(f"{robot.serial}.post_charge_push_distance_mm must be 0..20 mm")
        if not math.isfinite(float(robot.post_charge_push_speed_mps)) or not 0.001 <= float(robot.post_charge_push_speed_mps) <= 0.02:
            raise SeerFleetError(f"{robot.serial}.post_charge_push_speed_mps must be 0.001..0.02 m/s")
        if not math.isfinite(float(robot.post_charge_target_dz_mm)) or not -100.0 <= float(robot.post_charge_target_dz_mm) <= 0.0:
            raise SeerFleetError(f"{robot.serial}.post_charge_target_dz_mm must be -100..0 mm")
        if not str(robot.dock_charge_landmark).strip() or len(robot.dock_charge_landmark) > 80:
            raise SeerFleetError(f"{robot.serial}.dock_charge_landmark must be 1..80 chars")
        if robot.auto_charge_enabled and not str(robot.charge_cp).strip():
            raise SeerFleetError(f"{robot.serial}.charge_cp is required when auto_charge_enabled=true")
        if not 0.0 <= float(robot.low_soc) < float(robot.high_soc) <= 100.0:
            raise SeerFleetError(
                f"{robot.serial} requires 0 <= low_soc < high_soc <= 100"
            )
        for name in ("charge_do", "docked_signal_do"):
            value = int(getattr(robot, name))
            if not 0 <= value <= 255:
                raise SeerFleetError(f"{robot.serial}.{name} must be between 0 and 255")
        if int(robot.charge_do) == int(robot.docked_signal_do):
            raise SeerFleetError(
                f"{robot.serial}.charge_do and docked_signal_do must differ"
            )
        if float(robot.poll_interval_sec) < 0.2:
            raise SeerFleetError(f"{robot.serial}.poll_interval_sec must be >= 0.2")
        if int(robot.dock_confirm_count) < 1:
            raise SeerFleetError(f"{robot.serial}.dock_confirm_count must be >= 1")
        if float(robot.reconnect_delay_sec) < 0.2:
            raise SeerFleetError(f"{robot.serial}.reconnect_delay_sec must be >= 0.2")
        if float(robot.terminal_status_timeout_sec) < 0.0:
            raise SeerFleetError(f"{robot.serial}.terminal_status_timeout_sec must be >= 0")
        if float(robot.dock_position_tolerance_mm) <= 0:
            raise SeerFleetError(f"{robot.serial}.dock_position_tolerance_mm must be > 0")
        if float(robot.dock_angle_tolerance_deg) <= 0:
            raise SeerFleetError(f"{robot.serial}.dock_angle_tolerance_deg must be > 0")
        if float(robot.dock_release_position_tolerance_mm) < float(robot.dock_position_tolerance_mm):
            raise SeerFleetError(
                f"{robot.serial}.dock_release_position_tolerance_mm must be >= dock_position_tolerance_mm"
            )
        if float(robot.dock_release_angle_tolerance_deg) < float(robot.dock_angle_tolerance_deg):
            raise SeerFleetError(
                f"{robot.serial}.dock_release_angle_tolerance_deg must be >= dock_angle_tolerance_deg"
            )
        if not 1.0 <= float(robot.post_push_distance_mm) <= 200.0:
            raise SeerFleetError(f"{robot.serial}.post_push_distance_mm must be 1..200 mm")
        if not 0.005 <= float(robot.post_push_speed_mps) <= 0.1:
            raise SeerFleetError(f"{robot.serial}.post_push_speed_mps must be 0.005..0.1 m/s")

        for name in (
            "state_port",
            "control_port",
            "task_port",
            "config_port",
            "other_port",
        ):
            value = getattr(robot, name)
            if not 1 <= int(value) <= 65535:
                raise SeerFleetError(
                    f"{robot.serial}.{name} must be between 1 and 65535"
                )
        if robot.serial in seen:
            raise SeerFleetError(f"duplicate robot id: {robot.serial}")
        seen.add(robot.serial)
    return normalized


def load_seer_fleet(
    path: Union[str, Path],
) -> Tuple[SeerRobotConfig, ...]:
    """Load and validate ``[[robot]]`` entries from a SEER fleet TOML file."""

    fleet_path = Path(path)
    if not fleet_path.is_file():
        raise SeerFleetError(f"SEER fleet file not found: {fleet_path}")
    try:
        with fleet_path.open("rb") as handle:
            data = tomllib.load(handle)
    except (OSError, tomllib.TOMLDecodeError) as exc:
        raise SeerFleetError(f"cannot read SEER fleet file {fleet_path}: {exc}") from exc
    raw_robots = data.get("robot")
    if not isinstance(raw_robots, list) or not raw_robots:
        raise SeerFleetError(f"no [[robot]] entries in {fleet_path}")
    robots = []
    for index, raw in enumerate(raw_robots):
        if not isinstance(raw, Mapping):
            raise SeerFleetError(f"robot #{index + 1} must be a TOML table")
        robots.append(SeerRobotConfig.from_mapping(raw, index=index))
    return validate_seer_fleet(robots)


def _toml_quote(value: object) -> str:
    """Return a TOML basic string using JSON-compatible escaping."""

    import json

    return json.dumps(str(value), ensure_ascii=False)


def _render_robot_block(robot: SeerRobotConfig) -> str:
    """Serialize exactly one validated ``[[robot]]`` entry."""

    q = _toml_quote
    lines = [
        "[[robot]]",
        f"id = {q(robot.serial)}",
        f"simulator = {str(bool(robot.simulator)).lower()}",
        f"vehicle_ip = {q(robot.vehicle_ip)}",
        f"x = {float(robot.x)}",
        f"y = {float(robot.y)}",
        f"theta = {float(robot.theta)}",
        f"battery = {float(robot.battery)}",
        f"charging = {str(bool(robot.charging)).lower()}",
        f"state_port = {int(robot.state_port)}",
        f"control_port = {int(robot.control_port)}",
        f"task_port = {int(robot.task_port)}",
        f"config_port = {int(robot.config_port)}",
        f"other_port = {int(robot.other_port)}",
        f"motor_names = {q(robot.motor_names)}",
    ]
    if robot.mqtt_host is not None:
        lines.append(f"mqtt_host = {q(robot.mqtt_host)}")
    if robot.mqtt_port is not None:
        lines.append(f"mqtt_port = {int(robot.mqtt_port)}")
    lines.extend(
        [
            f"auto_start = {str(bool(robot.auto_start)).lower()}",
            f"auto_charge_enabled = {str(bool(robot.auto_charge_enabled)).lower()}",
            f"charger_auto_restore_enabled = {str(bool(robot.charger_auto_restore_enabled)).lower()}",
            f"charger_ip = {q(robot.charger_ip)}",
            f"auto_charge_mode = {q(robot.auto_charge_mode)}",
            f"dock_charge_landmark = {q(robot.dock_charge_landmark)}",
            f"dock_charge_mode = {q(robot.dock_charge_mode)}",
            f"post_charge_push_distance_mm = {float(robot.post_charge_push_distance_mm)}",
            f"post_charge_push_speed_mps = {float(robot.post_charge_push_speed_mps)}",
            f"post_charge_target_dz_mm = {float(robot.post_charge_target_dz_mm)}",
            f"charge_cp = {q(robot.charge_cp)}",
            f"low_soc = {float(robot.low_soc)}",
            f"high_soc = {float(robot.high_soc)}",
            f"charge_do = {int(robot.charge_do)}",
            f"docked_signal_do = {int(robot.docked_signal_do)}",
            f"poll_interval_sec = {float(robot.poll_interval_sec)}",
            f"dock_confirm_count = {int(robot.dock_confirm_count)}",
            f"reconnect_delay_sec = {float(robot.reconnect_delay_sec)}",
            f"terminal_status_timeout_sec = {float(robot.terminal_status_timeout_sec)}",
            f"dock_position_tolerance_mm = {float(robot.dock_position_tolerance_mm)}",
            f"dock_angle_tolerance_deg = {float(robot.dock_angle_tolerance_deg)}",
            f"dock_release_position_tolerance_mm = {float(robot.dock_release_position_tolerance_mm)}",
            f"dock_release_angle_tolerance_deg = {float(robot.dock_release_angle_tolerance_deg)}",
            f"post_push_enabled = {str(bool(robot.post_push_enabled)).lower()}",
            f"post_push_sql_enabled = {str(bool(robot.post_push_sql_enabled)).lower()}",
            f"post_push_path_nav_enabled = {str(bool(robot.post_push_path_nav_enabled)).lower()}",
            f"post_push_distance_mm = {float(robot.post_push_distance_mm)}",
            f"post_push_speed_mps = {float(robot.post_push_speed_mps)}",
        ]
    )
    return "\n".join(lines)


def _write_validated_fleet_text(target: Path, content: str) -> Path:
    """Validate fleet text through the normal loader, then atomically commit it."""

    target.parent.mkdir(parents=True, exist_ok=True)
    tmp = target.with_suffix(target.suffix + ".tmp")
    tmp.write_text(content, encoding="utf-8")
    try:
        load_seer_fleet(tmp)
        tmp.replace(target)
    except Exception:
        try:
            tmp.unlink(missing_ok=True)
        except OSError:
            pass
        raise
    return target


def save_seer_fleet(
    path: Union[str, Path],
    robots: Sequence[SeerRobotConfig],
) -> Path:
    """Atomically save validated ``[[robot]]`` entries to a fleet TOML file.

    This writer intentionally serializes only fields understood by
    :func:`load_seer_fleet`, making WebUI-edited charging settings deterministic
    and safe to reload.
    """

    normalized = validate_seer_fleet(robots)
    target = Path(path)
    sections = [
        "# Managed by SEER WebUI. Auto-charge parameters can be edited from the Auto Charge page.\n"
        "# vehicle_ip remains owned by each AMR entry; it is not edited by the auto-charge form."
    ]
    sections.extend(_render_robot_block(robot) for robot in normalized)
    return _write_validated_fleet_text(target, "\n\n".join(sections) + "\n")


def _raw_robot_blocks(text: str) -> tuple[str, list[tuple[str, Mapping[str, Any]]]]:
    """Split an existing fleet file while retaining each raw robot table verbatim.

    This matters for old installations: keys that did not exist in an older
    ``robots.toml`` must stay absent for AMRs that were not part of the current
    launch.  Round-tripping those rows through :class:`SeerRobotConfig` would
    otherwise turn implicit dataclass defaults into explicit operator settings.
    """

    matches = list(re.finditer(r"(?m)^[ \t]*\[\[robot\]\][ \t]*(?:#.*)?$", text))
    if not matches:
        raise SeerFleetError("no [[robot]] entries in existing fleet file")
    prefix = text[: matches[0].start()]
    result: list[tuple[str, Mapping[str, Any]]] = []
    for index, match in enumerate(matches):
        end = matches[index + 1].start() if index + 1 < len(matches) else len(text)
        block = text[match.start() : end]
        try:
            parsed = tomllib.loads(block)
        except tomllib.TOMLDecodeError as exc:
            raise SeerFleetError(f"cannot parse existing robot block #{index + 1}: {exc}") from exc
        rows = parsed.get("robot")
        if not isinstance(rows, list) or len(rows) != 1 or not isinstance(rows[0], Mapping):
            raise SeerFleetError(f"existing robot block #{index + 1} is invalid")
        result.append((block, rows[0]))
    return prefix, result


def merge_save_seer_fleet(
    path: Union[str, Path],
    robots: Sequence[SeerRobotConfig],
) -> Path:
    """Update selected robot profiles while preserving inactive rows verbatim.

    Direct BAT launches may start only a subset of previously configured AMRs.
    Selected rows are replaced with the current fully serialized profile, while
    unrelated ``[[robot]]`` blocks are copied byte-for-byte from the existing
    file.  That preserves both their settings and the distinction between an old
    key that was *absent* and a new setting that an operator explicitly saved.
    Matching uses ``vehicle_ip`` first and robot ``id`` second.
    """

    selected = tuple(validate_seer_fleet(robots))
    target = Path(path)
    if not target.is_file():
        return save_seer_fleet(target, selected)

    # Refuse to rewrite a damaged live manifest.  Silently rebuilding it would
    # be worse than surfacing the error because it could discard operator data.
    load_seer_fleet(target)
    text = target.read_text(encoding="utf-8")
    prefix, raw_blocks = _raw_robot_blocks(text)

    by_ip = {
        str(robot.vehicle_ip).strip(): robot
        for robot in selected
        if str(robot.vehicle_ip).strip()
    }
    by_serial = {robot.serial: robot for robot in selected}
    emitted: set[str] = set()
    out_blocks: list[str] = []

    for raw_block, raw in raw_blocks:
        old_ip = str(raw.get("vehicle_ip") or "").strip()
        old_serial = str(raw.get("id") or "").strip()
        replacement = by_ip.get(old_ip) or by_serial.get(old_serial)
        if replacement is None:
            out_blocks.append(raw_block.strip("\n"))
            continue
        if replacement.serial not in emitted:
            out_blocks.append(_render_robot_block(replacement))
            emitted.add(replacement.serial)

    for robot in selected:
        if robot.serial not in emitted:
            out_blocks.append(_render_robot_block(robot))
            emitted.add(robot.serial)

    header = prefix.rstrip("\n")
    sections = ([header] if header else []) + out_blocks
    return _write_validated_fleet_text(target, "\n\n".join(sections) + "\n")

