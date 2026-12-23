"""Persistent launch settings shared by Windows BAT launchers and the WebUI."""

from __future__ import annotations

import json
import os
import re
from pathlib import Path
from typing import Any, Mapping


DEFAULT_MQTT_HOST = "127.0.0.1"
DEFAULT_MQTT_PORT = 1883

DEFAULT_SQL_CONFIG = {
    "server": r"192.168.20.70\SQLEXPRESS",
    "port": 1433,
    "database": "DB_AMR",
    "username": "daekhon",
    "password": "1234",
    "schema": "dbo",
    "table": "TB_AMR",
    "robot_id": "Lab2m",
    "robot_key": "",
    "windows_auth": False,
    "driver": "ODBC Driver 18 for SQL Server",
    "poll_interval_sec": 0.5,
    "command_timeout_sec": 900.0,
    "encrypt": True,
    "trust_server_certificate": True,
    "auto_connect": False,
    "startup_clear_commands": False,
    "camera_dock_mode": "marker_charge_creep",
}


def split_amr_ips(value: Any) -> list[str]:
    """Normalize a string/list of AMR addresses while preserving order."""

    if value is None:
        return []
    if isinstance(value, str):
        items = re.split(r"[\s,;]+", value.strip())
    elif isinstance(value, (list, tuple)):
        items = []
        for item in value:
            items.extend(re.split(r"[\s,;]+", str(item).strip()))
    else:
        items = [str(value).strip()]
    return list(dict.fromkeys(item for item in items if item))


def normalize_launch_config(raw: Mapping[str, Any] | None) -> dict[str, Any]:
    data = dict(raw or {})
    host = str(data.get("mqtt_host", DEFAULT_MQTT_HOST) or DEFAULT_MQTT_HOST).strip()
    if not host:
        host = DEFAULT_MQTT_HOST
    try:
        port = int(data.get("mqtt_port", DEFAULT_MQTT_PORT) or DEFAULT_MQTT_PORT)
    except (TypeError, ValueError) as exc:
        raise ValueError("mqtt_port must be an integer") from exc
    if not 1 <= port <= 65535:
        raise ValueError("mqtt_port must be between 1 and 65535")
    sql_raw = data.get("sql", {})
    sql = dict(DEFAULT_SQL_CONFIG)
    if isinstance(sql_raw, Mapping):
        for key in DEFAULT_SQL_CONFIG:
            if key in sql_raw:
                sql[key] = sql_raw[key]
    # Keep this JSON human-editable while still normalizing the common scalar types.
    sql["server"] = str(sql.get("server") or DEFAULT_SQL_CONFIG["server"]).strip()
    sql["database"] = str(sql.get("database") or "DB_AMR").strip()
    sql["username"] = str(sql.get("username") or "").strip()
    sql["password"] = str(sql.get("password") or "")
    sql["schema"] = str(sql.get("schema") or "dbo").strip()
    sql["table"] = str(sql.get("table") or "TB_AMR").strip()
    sql["robot_id"] = "Lab2m"
    sql["robot_key"] = str(sql.get("robot_key") or "").strip()
    sql["driver"] = str(sql.get("driver") or DEFAULT_SQL_CONFIG["driver"]).strip()
    sql["port"] = int(sql.get("port", 1433) or 1433)
    sql["poll_interval_sec"] = float(sql.get("poll_interval_sec", 0.5) or 0.5)
    sql["command_timeout_sec"] = float(sql.get("command_timeout_sec", 900.0) or 900.0)
    sql['camera_dock_mode'] = str(sql.get('camera_dock_mode') or 'marker_charge_creep')
    if sql['camera_dock_mode'] not in ('marker_charge_creep', 'marker_pin_insert', 'marker_two_stage', 'marker_reapproach', 'marker_heading_align'):
        raise ValueError('SQL 도킹 방식은 3번·4번·5번·6번이어야 합니다')
    for flag_name in ("windows_auth", "encrypt", "trust_server_certificate", "auto_connect", "startup_clear_commands"):
        value = sql.get(flag_name, DEFAULT_SQL_CONFIG[flag_name])
        if isinstance(value, bool):
            sql[flag_name] = value
        else:
            sql[flag_name] = str(value or "").strip().lower() in {"1", "true", "yes", "on"}
    # Startup SQL connection is never a motion authorization.
    sql["auto_connect"] = False
    sql["startup_clear_commands"] = False
    return {
        "amr_ips": split_amr_ips(data.get("amr_ips", [])),
        "mqtt_host": host,
        "mqtt_port": port,
        "sql": sql,
    }


def load_launch_config(path: Path, *, missing_ok: bool = True) -> dict[str, Any]:
    path = Path(path)
    if not path.exists():
        if missing_ok:
            return normalize_launch_config({})
        raise FileNotFoundError(path)
    try:
        raw = json.loads(path.read_text(encoding="utf-8-sig"))
    except json.JSONDecodeError as exc:
        raise ValueError(f"launch config JSON is invalid: {exc}") from exc
    if not isinstance(raw, dict):
        raise ValueError("launch config JSON root must be an object")
    return normalize_launch_config(raw)


def save_launch_config(
    path: Path,
    *,
    amr_ips: Any | None = None,
    mqtt_host: str | None = None,
    mqtt_port: int | None = None,
    sql: Mapping[str, Any] | None = None,
) -> dict[str, Any]:
    """Update launch settings atomically while preserving unspecified values."""

    path = Path(path)
    current: dict[str, Any]
    if path.exists():
        try:
            loaded = json.loads(path.read_text(encoding="utf-8-sig"))
            current = dict(loaded) if isinstance(loaded, dict) else {}
        except (OSError, json.JSONDecodeError):
            current = {}
    else:
        current = {}

    if amr_ips is not None:
        current["amr_ips"] = split_amr_ips(amr_ips)
    if mqtt_host is not None:
        current["mqtt_host"] = str(mqtt_host).strip()
    if mqtt_port is not None:
        current["mqtt_port"] = int(mqtt_port)
    if sql is not None:
        current["sql"] = dict(sql)

    normalized = normalize_launch_config(current)
    # Keep the file intentionally small and human-editable.
    payload = {
        "amr_ips": normalized["amr_ips"],
        "mqtt_host": normalized["mqtt_host"],
        "mqtt_port": normalized["mqtt_port"],
        "sql": normalized["sql"],
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + f".{os.getpid()}.tmp")
    tmp.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    os.replace(tmp, path)
    return payload
