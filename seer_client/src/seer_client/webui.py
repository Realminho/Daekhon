"""Drop-in SEER WebUI assembled from the repository's unmodified WebUI.

Nothing in ``adaptor/`` is patched on disk.  This module creates a SEER
``AdaptorSpec``, keeps the original FileMonitor, and sends operator commands
as complete VDA5050 JSON. By default commands use a localhost TCP transport
to the Adapter for resilience; operators can switch to the production FMS MQTT
transport for end-to-end verification. It also supplies an in-process controller
that launches ``seer_client/run_adapter.py``.
"""

from __future__ import annotations

import os
import json
import hmac
import math
import base64
import hashlib
import signal
import shutil
import socket
import subprocess
import sys
import threading
import time
import uuid
import urllib.parse
import webbrowser
from dataclasses import dataclass, replace
from datetime import date
from pathlib import Path
from types import MethodType
from typing import Callable, Mapping, Optional, Sequence, Tuple

from .auto_charge import AutoChargeConfig
from .charge_log_view import recent_events as recent_charge_events, recent_reasons
from .charger_app_manual import (
    ACTIONS as CHARGER_MANUAL_ACTIONS, send_charger_control,
    probe_charger_control_port, build_charger_control_preview,
    read_charger_app_status,
)
from .drive_limits import ManualDriveLimits
from .camera_calibration import (
    CalibrationStationaryFilter,
    DEFAULT_TARGETS_M,
    combine_steps,
    estimate_step,
    sample_is_usable,
)
from .fleet import (
    SeerFleetError,
    SeerRobotConfig,
    load_seer_fleet,
    merge_save_seer_fleet,
    validate_seer_fleet,
)
from .io_cache import SeerIOCache
from .jack_status import read_jack_status
from .runtime_mailbox import atomic_write_json, read_bytes_locked, read_bytes_snapshot, read_json_locked, read_json_snapshot
from .marker_target import (target_path as marker_target_path, load_target as load_marker_target,
    save_from_capture as save_marker_target_capture, load_tolerances as load_marker_tolerances,
    save_tolerances as save_marker_tolerances)
from .docking_profiles import (
    MAX_MODEL_FILE_BYTES,
    MODEL_UPLOAD_CHUNK_BYTES,
    docking_model_path,
    docking_profile_path,
    load_docking_profile,
    merge_docking_profile,
    parse_seer_model_bytes,
    profile_from_base_config,
    profile_with_model_file,
    save_docking_model_file,
    save_docking_profile,
)
from .status import read_controller_status_cache
from .sql_bridge import SqlBridge
from .launch_config import load_launch_config, save_launch_config
from .map_view import (
    SEER_MAP_INTERACTION_JS,
    clear_active_route,
    read_map_cache,
    resolve_map_current_point_name,
    render_fleet_map_card,
    render_map_card,
    write_active_route,
)
from .recipe_builder import (
    RecipeBuilderError,
    delete_recipe,
    managed_recipe_names,
    redirect_result,
    render_builder_page,
    save_recipe,
)
from .platform_compat import install_fcntl_compat
from .vda5050_console import Vda5050Identity
from .vda5050_order import build_route_order, build_vda_action
from .vda5050_trace import (
    Vda5050TraceStore,
    Vda5050WebSender,
    render_vda5050_page,
)


install_fcntl_compat()


SEER_PACKAGE_DIR = Path(__file__).resolve().parent
SEER_CLIENT_ROOT = SEER_PACKAGE_DIR.parents[1]
REPO_ROOT = SEER_CLIENT_ROOT.parent
ADAPTOR_ROOT = REPO_ROOT / "adaptor"
RUN_ADAPTER = SEER_CLIENT_ROOT / "run_adapter.py"
PRINT_LOG = SEER_CLIENT_ROOT / "print_log.py"


_SEER_MAP_VIEWS = {}
_SEER_IO_VIEWS = {}
_SEER_RECIPE_ACTION_TYPES = {}
_SQL_CURRENT_POINT_LATCH = {}
_SQL_CURRENT_POINT_LATCH_LOCK = threading.Lock()
# Manual ChargerApp trial results: never interpreted as proof of charger mode.
_SEER_CHARGER_MANUAL_LOCK = threading.Lock()
_SEER_CHARGER_MANUAL_LAST = {}
_SEER_CHARGER_MANUAL_AT = {}
from .charger_transaction import ChargerTransactionLock
_SEER_CHARGER_TX_LOCK = ChargerTransactionLock()  # shared across WebUI/Adapter OS processes
_RECIPE_ACTION_COUNTER_LOCK = threading.Lock()
_RECIPE_ACTION_COUNTER_FILE = "recipe-action-counts.json"
DEFAULT_LAUNCH_CONFIG_PATH = REPO_ROOT / "webui_launch_config.json"


class ChargerSequenceBlocked(RuntimeError):
    def __init__(self, message: str, code: str):
        super().__init__(message)
        self.code = code


def _charger_status_fields(payload):
    if not isinstance(payload, Mapping) or not payload.get("read_success"):
        raise ChargerSequenceBlocked(
            "19106 getStatus 수신 실패: 충전기 상태를 확인할 수 없어 제어 차단", "CHARGER_19106_STATUS_UNAVAILABLE")
    raw = payload.get("response_json") or {}
    physical = raw.get("status") if isinstance(raw, Mapping) else None
    if not isinstance(physical, Mapping):
        raise ChargerSequenceBlocked("19106 응답에 status 객체가 없습니다", "CHARGER_19106_STATUS_INVALID")
    initial = raw.get("init_status", {}) if isinstance(raw, Mapping) else {}
    return physical, (initial if isinstance(initial, Mapping) else {})


def _charger_is_charging(physical, initial):
    # init_status is the LAST requested action, not measured charger output.
    # It can remain start_charging=True after charging has physically stopped.
    try:
        current = float(physical.get("output_current"))
    except (TypeError, ValueError):
        return True  # Unknown current => fail closed for mode changes.
    if not math.isfinite(current):
        return True
    mode = str(physical.get("charging_mode", "") or "").strip().upper()
    # Some chargers report SEMI_AUTO_CHARGING even after output has stopped.
    # The mode label by itself does not prove current is flowing; when
    # zero-current + STANDBY is reported, do not infer charging from the label.
    if mode in {"SEMI_AUTO_CHARGE", "SEMI_AUTO_CHARGING"} and abs(current) <= 0.3:
        equipment = str(physical.get("equipment_status", "") or "").strip().upper()
        return equipment not in {"STANDBY", "IDLE", "STOPPED"}
    return current > 0.3 or ("CHARGING" in mode and not mode.startswith("NOT_"))


def _charger_is_stopped(physical, initial):
    # Only physical getStatus data may confirm a stop; never use init_status.
    try:
        current = float(physical.get("output_current"))
    except (TypeError, ValueError):
        return False
    if not math.isfinite(current) or abs(current) > 0.3:
        return False
    mode = str(physical.get("charging_mode", "") or "").strip().upper()
    if mode in {"NOT_CHARGING", "IDLE", "STANDBY"}:
        return True
    # Some firmware keeps its semi-auto mode label after output has stopped.
    # Require BOTH zero current and a non-running equipment state so an
    # active-but-currentless SEMI_AUTO_CHARGE is not mistaken for a stop.
    if mode in {"SEMI_AUTO_CHARGE", "SEMI_AUTO_CHARGING"}:
        equipment = str(physical.get("equipment_status", "") or "").strip().upper()
        return equipment in {"STANDBY", "IDLE", "STOPPED"}
    return False


def _charger_auto_mode_verified(physical):
    """Mode alone is determined solely by is_manual=False.

    is_auto and charging_mode are diagnostics, not requirements for AUTO.
    Electrical stop is verified separately before and after AUTO command.
    """
    return physical.get("is_manual") is False


def _charger_do_feedback(key: str, do_id: int):
    path = _SEER_IO_VIEWS.get(key)
    record = SeerIOCache.read(Path(path)) if path is not None else None
    if not isinstance(record, Mapping):
        return {"known": False, "state": None, "reason": "API 1013 DO 상태 캐시가 없습니다"}
    try:
        stamp = float(record.get("updated_at", 0))
        age = time.time() - stamp
    except (TypeError, ValueError):
        return {"known": False, "state": None, "reason": "DO 수신 시각을 확인할 수 없습니다"}
    if not 0 <= age <= 2.5:
        return {"known": False, "state": None, "reason": "DO 상태가 최신이 아닙니다", "age_s": round(age, 2)}
    for ch in (record.get("DO") or []):
        if not isinstance(ch, Mapping):
            continue
        try:
            match = int(ch.get("id", -1)) == int(do_id)
        except (ValueError, TypeError):
            continue
        if match and ch.get("valid") is True and type(ch.get("status")) is bool:
            return {"known": True, "state": ch["status"], "updated_at": stamp, "age_s": round(age, 2), "do_id": int(do_id)}
    return {"known": False, "state": None, "reason": f"DO{do_id} 실제 피드백이 없습니다"}


def _charger_do_on_vda(web, key: str, do_id: int, allow_enable: bool = False):
    """Verify AMR DO2 via Adapter API 6001/1013 before ChargerApp start.

    The previous VDA5050 delivery ACK meant queued, not executed. A special
    local Adapter handshake returns only after real API 1013 readback.
    """
    if int(do_id) != 2:
        raise ChargerSequenceBlocked("수동 충전 DO는 AMR DO2로 설정되어야 합니다", "DO2_CONFIG_MISMATCH")
    sender = (getattr(web, "_seer_vda_senders", {}) or {}).get(key)
    local = getattr(sender, "local_sender", None) if sender is not None else None
    if local is None or not callable(getattr(local, "confirm_manual_charger_amr_do2", None)):
        raise ChargerSequenceBlocked("AMR DO2 실제 실행 확인용 Local Adapter 연결이 없습니다", "DO2_LOCAL_PATH_MISSING")
    result = local.confirm_manual_charger_amr_do2(allow_enable=allow_enable)
    if not isinstance(result, Mapping) or result.get("confirmed") is not True or result.get("state") is not True:
        code = str(result.get("code", "DO2_ON_NOT_CONFIRMED") if isinstance(result, Mapping) else "DO2_ON_NOT_CONFIRMED")
        msg = str(result.get("error", "AMR DO2 실제 ON 피드백이 없습니다") if isinstance(result, Mapping) else "AMR DO2 확인 응답 형식 오류")
        raise ChargerSequenceBlocked(msg, code)
    return dict(result)


def _charger_send_existing_button_command(charger_ip, action):
    """Use the exact AppCharger command used by the existing UI buttons.

    In particular, STOP always uses the same manual_mode_switching=True,
    start_charging=False, stop_charging=True packet as the STOP button.
    AUTO is a separate packet with all three flags False.
    """
    if action == "stop_charge":
        return send_charger_control(charger_ip, "stop_charge", protocol="rbk16",
                                    message_type=1001, manual_mode_for_stop=True)
    return send_charger_control(charger_ip, action, protocol="rbk16", message_type=1001)


def _charger_execute_sequence(web, key, charger_ip, action, do_id, confirm_do2_on, *,
                              force_stop_before_auto=False, require_stopped_output=False):
    # One exclusive lock covering STOP → verified stop → MODE. Another operator
    # must not interleave charger requests during the transition.
    if not _SEER_CHARGER_TX_LOCK.acquire(blocking=False):
        raise ChargerSequenceBlocked("다른 충전기 제어 요청이 진행 중입니다", "CHARGER_SEQUENCE_BUSY")
    try:
        steps = []
        before = None
        physical, initial = {}, {}
        if action != "stop_charge":
            before = read_charger_app_status(charger_ip)
            physical, initial = _charger_status_fields(before)
            steps.append({"step": "getStatus-before", "port": 19106, "charging_mode": physical.get("charging_mode"),
                          "current_a": physical.get("output_current"), "is_manual": physical.get("is_manual"),
                          "equipment_status": physical.get("equipment_status")})
        if require_stopped_output and not _charger_is_stopped(physical, initial):
            raise ChargerSequenceBlocked("자동충전 감시 중 · 충전기 출력이 꺼진 것을 확인할 수 없어 수동 모드 전환을 보류합니다",
                                         "MANUAL_MODE_OUTPUT_NOT_STOPPED")
        if action == "start_charge":
            if physical.get("is_manual") is not True:
                raise ChargerSequenceBlocked("19106에서 수동 모드가 확인되지 않아 충전 시작을 차단합니다", "MANUAL_MODE_NOT_CONFIRMED")
            # A stale WebUI IO cache may be unknown or falsely ON.  The
            # Adapter must read CURRENT AMR API 1013, enable via API 6001 only
            # with operator consent, and confirm ON before charger API 1001.
            confirmed = _charger_do_on_vda(web, key, do_id, confirm_do2_on)
            steps.append({"step": "AMR-DO2-live-confirmed", "result": "actual-feedback-confirmed", "feedback": confirmed})
        stopped_for_mode = False
        if action in {"manual_mode", "automatic_mode"} and (
                (action == "automatic_mode" and force_stop_before_auto)
                or _charger_is_charging(physical, initial)
                or (action == "automatic_mode" and not _charger_is_stopped(physical, initial))):
            # Use the very same STOP command sent by the existing STOP button.
            # Do not combine STOP and AUTO flags in one request: STOP must
            # finish physically before the independent AUTO button command.
            stop = _charger_send_existing_button_command(charger_ip, "stop_charge")
            steps.append({"step": "stop-before-mode", "acknowledged": stop.get("acknowledged"),
                          "ret_code": stop.get("ret_code"), "response": stop.get("response_json")})
            if not stop.get("acknowledged"):
                raise ChargerSequenceBlocked("충전 중지 API가 수락되지 않아 모드 변경을 차단합니다", "STOP_BEFORE_MODE_REJECTED")
            # A single zero-current sample can be transient. Demand two
            # consecutive real getStatus stop observations before mode change.
            stable_stops = 0
            last_observation = None
            for _ in range(20):  # up to 8 s for the physical output to settle
                time.sleep(0.4)
                try:
                    observed = read_charger_app_status(charger_ip)
                    stop_physical, stop_initial = _charger_status_fields(observed)
                except (OSError, TimeoutError, ValueError, ChargerSequenceBlocked) as exc:
                    stable_stops = 0
                    last_observation = f"상태 조회 실패: {type(exc).__name__}: {exc}"
                    continue
                last_observation = (f"current={stop_physical.get('output_current')}, "
                                    f"mode={stop_physical.get('charging_mode')}, "
                                    f"equipment={stop_physical.get('equipment_status')}")
                stable_stops = stable_stops + 1 if _charger_is_stopped(stop_physical, stop_initial) else 0
                if stable_stops >= 2:
                    steps.append({"step": "stop-verified", "charging_mode": stop_physical.get("charging_mode"),
                                  "current_a": stop_physical.get("output_current"), "consecutive_reads": stable_stops})
                    break
            if stable_stops < 2:
                raise ChargerSequenceBlocked(
                    f"19106 충전 중단 피드백을 연속 2회 확인하지 못해 모드 변경 차단 ({last_observation})",
                    "STOP_BEFORE_MODE_UNVERIFIED")
            stopped_for_mode = True
        elif action == "automatic_mode":
            # Already stopped: do not send a redundant STOP. Double-check
            # the physical state before issuing the automatic-mode command.
            time.sleep(0.4)
            rechecked = read_charger_app_status(charger_ip)
            recheck_physical, recheck_initial = _charger_status_fields(rechecked)
            if not _charger_is_stopped(recheck_physical, recheck_initial):
                raise ChargerSequenceBlocked(
                    "충전 중단 상태 재확인에 실패하여 자동 모드 전환 차단 (다시 요청하세요)",
                    "STOP_BEFORE_MODE_UNVERIFIED")
            steps.append({"step": "already-stopped-verified", "charging_mode": recheck_physical.get("charging_mode"),
                          "current_a": recheck_physical.get("output_current"), "consecutive_reads": 2})
        # The charger may have stopped electrically while still finalizing its
        # internal STOP transition. Give STOP a settling gap before requesting
        # AUTO so the operator does not need to press the button a second time.
        if action == "automatic_mode" and stopped_for_mode:
            time.sleep(0.8)
        result = None
        # AUTO only: at most one controlled retry when the first accepted
        # request leaves the *physical* mode unconfirmed. Never retry STOP,
        # START, or MANUAL, and never retry on missing/unsafe readback.
        max_requests = 2 if action == "automatic_mode" else 1
        for attempt in range(max_requests):
            if attempt:
                # Recheck the current electrical state immediately before a
                # second mode request; never trust an earlier zero-current sample.
                time.sleep(0.8)
                try:
                    ready = read_charger_app_status(charger_ip)
                    ready_physical, ready_init = _charger_status_fields(ready)
                except (OSError, TimeoutError, ValueError, ChargerSequenceBlocked) as exc:
                    steps.append({"step": "auto-retry-skipped", "reason": "status-unavailable",
                                  "detail": f"{type(exc).__name__}: {exc}"})
                    break
                if (_charger_auto_mode_verified(ready_physical)
                        and _charger_is_stopped(ready_physical, ready_init)):
                    steps.append({"step": "auto-retry-skipped", "reason": "already-auto-and-output-stopped"})
                    result["verified"] = True
                    result["auto_mode_verified"] = True
                    result["charging_stopped_verified"] = True
                    result["verification_pending"] = False
                    result["readback_19106"] = {
                        "is_manual": ready_physical.get("is_manual"),
                        "is_auto": ready_physical.get("is_auto"),
                        "equipment_status": ready_physical.get("equipment_status"),
                        "charging_mode": ready_physical.get("charging_mode"),
                        "output_current": ready_physical.get("output_current"),
                        "output_voltage": ready_physical.get("output_voltage"),
                        "init_status": ready_init,
                    }
                    break
                if not _charger_is_stopped(ready_physical, ready_init):
                    steps.append({"step": "auto-retry-skipped", "reason": "not-confirmed-stopped",
                                  "charging_mode": ready_physical.get("charging_mode"),
                                  "current_a": ready_physical.get("output_current")})
                    break
            reply = _charger_send_existing_button_command(charger_ip, action)
            if result is None:
                result = reply
            else:
                # Preserve the last wire response, but retain the first one in
                # sequence_steps so ACK and actual mode verification are distinct.
                result.update(reply)
            steps.append({"step": "requested-command", "action": action,
                          "attempt": attempt + 1, "acknowledged": reply.get("acknowledged"),
                          "ret_code": reply.get("ret_code")})
            result["sequence_steps"] = steps
            result["verified"] = False
            result["verification_pending"] = not bool(reply.get("acknowledged"))
            result["auto_mode_attempts"] = attempt + 1 if action == "automatic_mode" else None
            if not reply.get("acknowledged"):
                break  # A rejected request must not be re-sent blindly.
            stable_stopped_for_retry = 0
            # Each physical sample comes from live 19106 getStatus. A successful
            # TCP/API ACK alone does not prove mode change.
            for index in range(8):
                if index:
                    time.sleep(0.4)
                try:
                    after = read_charger_app_status(charger_ip)
                    p, init = _charger_status_fields(after)
                    result["readback_19106"] = {
                        "is_manual": p.get("is_manual"), "is_auto": p.get("is_auto"),
                        "equipment_status": p.get("equipment_status"),
                        "charging_mode": p.get("charging_mode"), "output_current": p.get("output_current"),
                        "output_voltage": p.get("output_voltage"), "init_status": init,
                    }
                    # AUTO identification is based only on is_manual.
                    # Sequence completion separately requires stopped output.
                    if action == "automatic_mode":
                        result["auto_mode_verified"] = _charger_auto_mode_verified(p)
                        result["charging_stopped_verified"] = _charger_is_stopped(p, init)
                    result["verified"] = {
                        "manual_mode": p.get("is_manual") is True,
                        "automatic_mode": (_charger_auto_mode_verified(p)
                                           and _charger_is_stopped(p, init)),
                        "start_charge": _charger_is_charging(p, init) and (
                            float(p.get("output_current") or 0.0) > 0.3),
                        "stop_charge": _charger_is_stopped(p, init),
                    }[action]
                    stable_stopped_for_retry = (stable_stopped_for_retry + 1
                        if _charger_is_stopped(p, init) else 0)
                    if result["verified"]:
                        break
                except (OSError, TimeoutError, ValueError, ChargerSequenceBlocked) as exc:
                    stable_stopped_for_retry = 0
                    result["readback_error"] = f"{type(exc).__name__}: {exc}"
            result["verification_pending"] = not bool(result["verified"])
            if result["verified"]:
                break
            if action != "automatic_mode" or stable_stopped_for_retry < 2:
                break
            # A single further AUTO request is allowed only while manual
            # remains enabled and electrical output is confirmed stopped.
            # No duplicate AUTO command when is_manual=False, regardless
            # of is_auto or a stale SEMI_AUTO_CHARGING mode label.
        if result is not None:
            result["sequence_steps"] = steps
            if result.get("verified"):
                result["message"] += " · 19106 실제 상태 확인 완료"
            elif result.get("acknowledged") and action == "automatic_mode":
                last = result.get("readback_19106") or {}
                result["message"] += (" · 자동모드(is_manual=false) 또는 충전 출력 중지 확인 대기"
                                      f" (is_manual={last.get('is_manual')},"
                                      f" charging_mode={last.get('charging_mode')}, current={last.get('output_current')})")
            elif result.get("acknowledged"):
                result["message"] += " · API 수락, 실제 상태 반영 확인 중 (재조회 필요)"
            return result
        raise ChargerSequenceBlocked("19106 자동 모드 요청 결과가 없습니다", "AUTO_MODE_NO_RESPONSE")
    finally:
        _SEER_CHARGER_TX_LOCK.release()


def _mqtt_endpoint_online(host: str, port: int, timeout: float = 0.35) -> bool:
    try:
        with socket.create_connection((str(host).strip(), int(port)), timeout=timeout):
            return True
    except (OSError, ValueError, TypeError):
        return False


def _write_runtime_mqtt_config(path: Path, host: str, port: int) -> None:
    """Update only the MQTT broker endpoint in one generated runtime TOML."""

    path = Path(path)
    text = path.read_text(encoding="utf-8")
    text = _replace_scalar(text, "mqtt_broker", "host", _toml_string(str(host).strip()))
    text = _replace_scalar(text, "mqtt_broker", "port", str(int(port)))
    path.write_text(text, encoding="utf-8")



def _seed_sql_bridge_from_launch_config(
    bridge: SqlBridge,
    launch_config_path: Path,
    default_robot_key: str,
    valid_robot_keys: Sequence[str] = (),
) -> None:
    """Load human-editable SQL launch settings and bind the selected AMR.

    SQL credentials are Windows-auth by default; no password is persisted.  The
    runtime bridge config remains the operational copy, while
    webui_launch_config.json is the operator-editable source persisted by the SQL
    menu.
    """

    try:
        launch_cfg = load_launch_config(Path(launch_config_path), missing_ok=True)
        sql_raw = dict(launch_cfg.get("sql", {}) or {})
        base = bridge.config.persisted()
        base.update(sql_raw)
        base["robot_id"] = "Lab2m"
        saved_key = str(base.get("robot_key", "") or "").strip()
        valid_keys = {str(item or "").strip() for item in valid_robot_keys if str(item or "").strip()}
        if not saved_key or (valid_keys and saved_key not in valid_keys):
            base["robot_key"] = str(default_robot_key or "").strip()
        base["auto_connect"] = False
        base["startup_clear_commands"] = bool(base.get("startup_clear_commands", False))
        # AUTO CONFIG may intentionally contain a SQL-login password. Load it
        # into the bridge's in-memory credential slot so SQL authentication can
        # auto-connect without asking the operator at every WebUI launch.
        launch_password = str(sql_raw.get("password", "") or "")
        remembered = bridge.remember_config(base, password=launch_password)
        persisted_sql = remembered.persisted()
        if not remembered.windows_auth and launch_password:
            persisted_sql["password"] = launch_password
        save_launch_config(Path(launch_config_path), sql=persisted_sql)
    except Exception as exc:  # startup must continue even if SQL config is malformed
        bridge.record_operator_event(
            "AUTO_CONNECT_CONFIG_ERROR",
            f"SQL 자동연결 config 적용 실패: {type(exc).__name__}: {exc}",
            level="ERROR",
        )


def _sql_bridge_state(web, robot_key: str) -> Mapping[str, object]:
    """Return the small live-state contract mirrored into MS-SQL."""
    from .motor_recovery import has_motor_fault

    key = str(robot_key or "").strip()
    if not key:
        return {"online": False, "status": "NO_ROBOT_SELECTED"}
    spec = getattr(web, "_specs", {}).get(key)
    if spec is None or getattr(spec, "manufacturer", "") != "seer":
        return {"online": False, "status": "UNKNOWN_ROBOT"}
    snapshot = web._monitor_snapshot(key)
    view = _SEER_MAP_VIEWS.get(key, {}) or {}
    controller = None
    controller_path = view.get("controller_status_path")
    if controller_path is not None:
        controller = read_controller_status_cache(Path(controller_path), max_age_sec=1.5)
    # Mirror the exact named Current Point source used by the WebUI map.
    # Do not maintain a second SQL-only position estimator: if the map says
    # LM1 -> LM2 -> LM3, amr_currentP must follow the same sequence.
    snapshot_position = (
        str(getattr(snapshot, "last_node_id", "") or "").strip()
        if snapshot is not None
        else ""
    )
    controller_position = ""
    task_status = None
    target_id = ""
    docking = False
    dock_actual = None
    if isinstance(controller, Mapping):
        controller_position = str(controller.get("current_station", "") or "").strip()
        task_status = controller.get("task_status")
        target_id = str(controller.get("target_id", "") or "").strip()
        dock_actual = controller.get("auto_charge_dock_actual_do")

    snapshot_driving = bool(getattr(snapshot, "driving", False)) if snapshot is not None else False
    controller_driving = task_status == 2
    driving_now = snapshot_driving or controller_driving

    map_cache_path = view.get("cache_path")
    current_position = ""
    if map_cache_path is not None:
        try:
            with _SQL_CURRENT_POINT_LATCH_LOCK:
                previous_current_point = str(_SQL_CURRENT_POINT_LATCH.get(key, "") or "")
            current_position = resolve_map_current_point_name(
                Path(map_cache_path),
                snapshot,
                position_unit=str(view.get("position_unit", "mm")),
                controller_status=controller,
                previous_point=previous_current_point,
                capture_radius_m=0.55,
            )
            if current_position:
                with _SQL_CURRENT_POINT_LATCH_LOCK:
                    _SQL_CURRENT_POINT_LATCH[key] = current_position
        except Exception:
            current_position = ""
    if not current_position:
        current_position = controller_position or snapshot_position
    current_position_source = "webui.map.current_point"

    # Prefer the real API 1013 DO feedback for docking.  The controller-status
    # auto-charge cache can remain stale when SAFE SQL TEST has auto-charge
    # disabled; seerSetDO refreshes the IO cache immediately, so this is the
    # correct source for deciding when DO5 has actually gone OFF before motion.
    binding = (getattr(web, "_seer_member_bindings", {}) or {}).get(key, {}) or {}
    dock_do = int(binding.get("docked_signal_do", 5))
    io_path = _SEER_IO_VIEWS.get(key)
    io_snapshot = SeerIOCache.read(Path(io_path)) if io_path is not None else None
    # Do not let an old API-1013 cache pin SQL departure forever.  The IO file
    # is written by the Adapter with updated_at; use it only while fresh.
    io_fresh = False
    if isinstance(io_snapshot, Mapping):
        try:
            io_age = max(0.0, time.time() - float(io_snapshot.get("updated_at", 0.0) or 0.0))
            io_fresh = io_age <= 2.0
        except (TypeError, ValueError):
            io_fresh = False
    if io_fresh and isinstance(io_snapshot, Mapping):
        for channel in io_snapshot.get("DO", []) or []:
            if not isinstance(channel, Mapping):
                continue
            try:
                channel_id = int(channel.get("id"))
            except (TypeError, ValueError):
                continue
            if channel_id == dock_do and bool(channel.get("valid", True)):
                dock_actual = bool(channel.get("status", False))
                break
    docking = dock_actual is True
    working = (
        str(getattr(snapshot, "working_state", "") or "").strip().upper()
        if snapshot is not None else ""
    )
    if snapshot is not None:
        adapter_online = getattr(snapshot, "adapter_online", None)
        if adapter_online is None:
            online = str(getattr(snapshot, "connection_state", "") or "").strip().upper() == "ONLINE"
        else:
            online = bool(adapter_online)
    else:
        online = False
    fresh = bool(getattr(snapshot, "state_fresh", True)) if snapshot is not None else False
    if not fresh:
        online = False
    battery = getattr(snapshot, "battery_soc", None) if snapshot is not None else None
    try:
        battery_value = None if battery is None else float(battery)
    except (TypeError, ValueError):
        battery_value = None
    return {
        "online": online,
        "robot_ip": str(getattr(spec, "vehicle_host", "") or ""),
        "motor_recovery_wait": bool(isinstance(controller,Mapping) and (
            controller.get('motor_recovery_hold') or
            (controller.get('motor_fault_recovery') or {}).get('state') in {
                'STOPPING','RECOVERY_DELAY','PULSE_PRECHECK','SOFT_ESTOP_ON','SOFT_ESTOP_HOLD','SOFT_ESTOP_OFF',
                'PULSE_VERIFY','PULSE_RETRY_WAIT','VERIFYING'} or
            has_motor_fault(controller.get('controller_alarms') or {}))),
        "motor_recovery_message": str(((controller or {}).get('motor_fault_recovery') or {}).get('message','')),
        "battery": battery_value,
        "charging": bool(getattr(snapshot, "charging", False)) if snapshot is not None else False,
        "current_position": current_position,
        "status": working or str(getattr(snapshot, "operating_mode", "") or "UNKNOWN"),
        "driving": driving_now,
        "current_position_source": current_position_source,
        "emergency": str(getattr(snapshot, "active_emergency_stop", "") or "") if snapshot is not None else "",
        "order_id": str(getattr(snapshot, "order_id", "") or "") if snapshot is not None else "",
        "task_status": task_status,
        "target_id": target_id,
        "controller_instance_id": str((controller or {}).get('controller_instance_id') or ''),
        "dock_coordination": dict((controller or {}).get('dock_coordination') or {}),
        "auto_charge_runtime_enabled": (controller or {}).get('auto_charge_enabled'),
        "external_move_hold": (controller or {}).get('auto_charge_external_departure_override'),
        "external_move_hold_reason": str((controller or {}).get('auto_charge_external_departure_reason') or ''),
        "charger_preflight": dict((controller or {}).get('charger_preflight') or {}),
        "docking": docking,
        "docking_actual": dock_actual,
        # Action IDs and terminal statuses are published by the *same* Adapter
        # that executes Camera menu LIVE. SQL never estimates docking success.
        "instant_action_states": tuple(getattr(snapshot, "instant_action_states", ()) or ()) if snapshot else (),
        "camera_dock_live_active": any(
            isinstance(item, Mapping)
            and str(item.get("actionType", "") or "") == "seerCameraDock"
            and str(item.get("actionStatus", "") or "").upper() in {"RUNNING", "WAITING", "INITIALIZING"}
            for item in (getattr(snapshot, "instant_action_states", ()) or ())
        ) if snapshot else False,
    }


def _sql_bridge_send_target(web, robot_key: str, target: str) -> tuple[bool, str, str]:
    """Send one DB-issued named target through the Adapter's local VDA path."""

    key = str(robot_key or "").strip()
    target_id = str(target or "").strip()
    if not key:
        return False, "SQL 설정에서 제어할 AMR을 선택하세요", ""
    if not target_id:
        return False, "목표 위치가 비어 있습니다", ""
    spec = getattr(web, "_specs", {}).get(key)
    if spec is None or getattr(spec, "manufacturer", "") != "seer":
        return False, f"unknown SEER AMR: {key}", ""
    view = _SEER_MAP_VIEWS.get(key, {}) or {}
    cache_path = view.get("cache_path")
    model = read_map_cache(Path(cache_path)) if cache_path is not None else None
    if isinstance(model, Mapping):
        known = {
            str(item.get("name", "") or "").strip()
            for item in model.get("advanced_points", ()) or ()
            if isinstance(item, Mapping) and str(item.get("name", "") or "").strip()
        }
        if known and target_id not in known:
            return False, f"맵에 없는 목표 위치입니다: {target_id}", ""
    trace = (getattr(web, "_seer_vda_traces", {}) or {}).get(key)
    sender = (getattr(web, "_seer_vda_senders", {}) or {}).get(key)
    if trace is None or sender is None:
        return False, "SEER VDA5050 command transport is unavailable", ""
    try:
        order_id = trace.factory.next_order_id("SQL")
        map_id = str(model.get("map_name", "") if isinstance(model, Mapping) else "")
        # SQL-issued CP moves use the same final straight-push settings as
        # the Auto Charge page.  The SQL bridge itself has no separate push
        # configuration, so operators have one source of truth for CP docking.
        binding = (getattr(web, "_seer_member_bindings", {}) or {}).get(key, {}) or {}
        post_push_enabled = bool(binding.get("post_push_sql_enabled", binding.get("post_push_enabled", False)))
        post_push_distance_mm = float(binding.get("post_push_distance_mm", 20.0) or 20.0)
        post_push_speed_mps = float(binding.get("post_push_speed_mps", 0.02) or 0.02)

        is_charge_point = target_id.upper().startswith("CP")
        if isinstance(model, Mapping):
            for item in model.get("advanced_points", ()) or ():
                if not isinstance(item, Mapping):
                    continue
                if str(item.get("name", "") or "").strip() != target_id:
                    continue
                klass = str(
                    item.get("class", item.get("className", "")) or ""
                ).strip().lower()
                is_charge_point = klass == "chargepoint" or "charge" in klass or is_charge_point
                break

        node_actions = None
        if post_push_enabled and is_charge_point:
            if not 1.0 <= post_push_distance_mm <= 200.0:
                return False, "CP 추가 전진 거리는 1~200 mm여야 합니다", ""
            if not 0.005 <= post_push_speed_mps <= 0.1:
                return False, "CP 추가 전진 속도는 0.005~0.1 m/s여야 합니다", ""
            node_actions = {
                target_id: [
                    build_vda_action(
                        "seerCpPostPushArm",
                        {"target_id": target_id},
                        action_id=trace.factory.next_action_id("seerCpPostPushArm"),
                        blocking_type="HARD",
                    ),
                    build_vda_action(
                        "seerMoveStraightMM",
                        {
                            "distance_mm": post_push_distance_mm,
                            "speed_mps": post_push_speed_mps,
                        },
                        action_id=trace.factory.next_action_id("seerMoveStraightMM"),
                        blocking_type="HARD",
                    ),
                ]
            }

        payload = build_route_order(
            trace.factory,
            order_id=order_id,
            route_points=[target_id],
            map_cache_path=cache_path,
            position_unit=str(view.get("position_unit", "mm")),
            orientation_unit=str(view.get("orientation_unit", "deg")),
            map_id=map_id,
            node_actions=node_actions,
        )
        # DB automation is intentionally delivered directly to the local Adapter
        # so it does not depend on an external MQTT broker being available.
        local_sender = getattr(sender, "local_sender", None)
        if local_sender is None:
            delivered, message = sender.send_order(
                payload,
                {"source_user": "mssql", "confirmed": True, "source": "mssql-bridge"},
            )
        else:
            delivered, message = local_sender.send_vda(
                "order",
                payload,
                {"source_user": "mssql", "confirmed": True, "source": "mssql-bridge"},
            )
            if delivered:
                trace.record(
                    "order",
                    payload,
                    direction="MSSQL LOCAL VDA TX",
                    transport="MS-SQL → WebUI → localhost TCP → Adapter",
                )
        return bool(delivered), str(message or ""), str(order_id)
    except (OSError, RuntimeError, ValueError, ConnectionError, TypeError) as exc:
        return False, f"{type(exc).__name__}: {exc}", ""

def _sql_bridge_camera_action(web, robot_key: str, *, cancel: bool = False):
    """Dispatch Camera menu's existing LIVE mode-3/stop VDA instant action.

    SQL does not reimplement camera alignment, DO2, IMU push or charge timeout.
    All of those remain owned by the original seerCameraDock handler.
    """
    key = str(robot_key or "").strip()
    spec = (getattr(web, "_specs", {}) or {}).get(key)
    if spec is None or getattr(spec, "manufacturer", "") != "seer":
        return False, f"unknown SEER AMR: {key}", ""
    trace = (getattr(web, "_seer_vda_traces", {}) or {}).get(key)
    sender = (getattr(web, "_seer_vda_senders", {}) or {}).get(key)
    if trace is None or sender is None:
        return False, "SEER VDA5050 command transport is unavailable", ""
    try:
        action_type = "seerCancelActiveAction" if cancel else "seerCameraDock"
        sql_config = getattr(getattr(web, "_seer_sql_bridge", None), "config", None)
        selected_mode = str(getattr(sql_config, "camera_dock_mode", "marker_charge_creep"))
        if selected_mode not in ("marker_charge_creep", "marker_pin_insert", "marker_two_stage", "marker_reapproach", "marker_heading_align"):
            raise ValueError("SQL 도킹 방식은 3번·4번·5번·6번이어야 합니다")
        parameters = {} if cancel else {"dock_mode": selected_mode,
                                        "approach_from_landmark": True,"sql_move_handoff":True}
        payload = trace.factory.instant_action(
            action_type, parameters, blocking_type="NONE"
        )
        actions = payload.get("actions", [])
        action_id = str(actions[0].get("actionId", "") or "") if actions else ""
        if not action_id:
            return False, "Camera actionId를 발급하지 못했습니다", ""
        metadata = {"source_user": "mssql", "confirmed": True,
                    "source": "mssql-camera-dock-stop" if cancel else ({"marker_pin_insert": "mssql-camera-dock-mode4", "marker_two_stage": "mssql-camera-dock-mode5", "marker_reapproach": "mssql-camera-dock-mode6", "marker_heading_align": "mssql-camera-dock-mode7"}.get(selected_mode, "mssql-camera-dock-mode3"))}
        local_sender = getattr(sender, "local_sender", None)
        if local_sender is None:
            delivered, message = sender.send_exact("instantActions", payload, metadata)
        else:
            delivered, message = local_sender.send_vda("instantActions", payload, metadata)
            if delivered:
                trace.record("instantActions", payload, direction="MSSQL LOCAL VDA TX",
                             transport="MS-SQL → WebUI → localhost TCP → Adapter")
        return bool(delivered), str(message or ""), action_id if delivered else ""
    except (OSError, RuntimeError, ValueError, ConnectionError, TypeError) as exc:
        return False, f"{type(exc).__name__}: {exc}", ""


def _sql_bridge_send_dock(web, robot_key: str) -> tuple[bool, str, str]:
    return _sql_bridge_camera_action(web, robot_key)


def _sql_bridge_cancel_dock(web, robot_key: str) -> tuple[bool, str, str]:
    return _sql_bridge_camera_action(web, robot_key, cancel=True)


def _charger_stop_via_adapter(web,key):
    return _charger_action_via_adapter(web,key,'seerStopCharging','webui-charger-stop')


def _charger_start_via_adapter(web,key):
    return _charger_action_via_adapter(web,key,'seerStartCharging','webui-charger-start')


def _manual_charge_sql_block(status, key):
    """Only a command for this AMR can reserve its charge/departure path."""
    if not status.get("enabled"):
        return ""
    selected = str((status.get("config") or {}).get("robot_key") or "").strip()
    if selected and selected != key:
        return ""
    active = status.get("active") or {}
    row = status.get("row") or status.get("last_received_row") or {}
    target = str(active.get("target") or row.get("amr_targetP") or "").strip()
    pending = bool(row.get("amr_move") is True and row.get("amr_move_complete") is not True and target)
    # A quarantined pre-connect command cannot dispatch a move. It must not
    # block an otherwise safe, stationary manual charge. Live motion still blocks.
    if status.get("await_neutral_command") is True:
        pending = False
    if active or row.get("amr_moving") is True or pending:
        return f"SQL 이동 또는 도킹 명령 처리 중 · 목표 {target or '-'} · 완료/정지 확인 후 수동 충전 가능"
    return ""


def _charger_action_via_adapter(web,key,action_type,source):
    trace=(getattr(web,'_seer_vda_traces',{}) or {}).get(key)
    sender=(getattr(web,'_seer_vda_senders',{}) or {}).get(key)
    if trace is None or sender is None:return False,'Adapter 충전 제어 연결이 없습니다',''
    payload=trace.factory.instant_action(action_type,{},blocking_type='NONE')
    action_id=str(payload['actions'][0]['actionId'])
    metadata=dict(source=source,source_user='webui',confirmed=True)
    local=getattr(sender,'local_sender',None)
    ok,message=(local.send_vda('instantActions',payload,metadata) if local is not None
        else sender.send_exact('instantActions',payload,metadata))
    return bool(ok),str(message or ''),action_id if ok else ''


def _controller_mode3_dock_active(controller: Mapping[str, object]) -> bool:
    dock = controller.get('dock_charge')
    dock = dock if isinstance(dock, Mapping) else {}
    state = str(dock.get('state', '') or '').lower()
    recovery=controller.get('motor_fault_recovery') or {}
    held=(recovery.get('dock_motor_charger_hold') or recovery.get('mode6_charger_hold')) if isinstance(recovery,Mapping) else None
    if isinstance(held,Mapping) and held.get('state') in {'RETAINED','RESTORING','VERIFIED','UNCONFIRMED'}:
        return True
    live_flag = bool(controller.get('mode3_camera_motion_owned', False))
    if live_flag:
        return True
    # The completion snapshot can retain an older owner diagnostic. A finished
    # session uses the ordinary charging STOP button; it has no START keeper.
    if state in {'success', 'failed', 'cancelled', 'canceled', 'finished'}:
        return False
    owner = dock.get('mode3_output_owner')
    owned = isinstance(owner, Mapping) and owner.get('active') is True
    return bool(owned or (dock.get('dock_mode') in ("marker_charge_creep", "marker_pin_insert", "marker_two_stage", "marker_reapproach", "marker_heading_align")
                         and state in {'running', 'accepted', 'initializing'}))


def _sql_bridge_prepare_departure(web, robot_key: str) -> tuple[bool, str]:
    """Stop charging/DO5 and reserve the AMR for a DB-issued navigation.

    This is deliberately one adapter-side action rather than two raw DO writes.
    The adapter cancels the auto-charge hysteresis cycle first, then holds the
    Charge DO and Docking DO OFF so the next supervisor poll cannot re-enable
    them while SqlBridge waits for DO5 feedback to fall.
    """

    key = str(robot_key or "").strip()
    if not key:
        return False, "SQL 설정에서 제어할 AMR을 선택하세요"
    spec = getattr(web, "_specs", {}).get(key)
    if spec is None or getattr(spec, "manufacturer", "") != "seer":
        return False, f"unknown SEER AMR: {key}"
    trace = (getattr(web, "_seer_vda_traces", {}) or {}).get(key)
    sender = (getattr(web, "_seer_vda_senders", {}) or {}).get(key)
    if trace is None or sender is None:
        return False, "SEER VDA5050 command transport is unavailable"
    try:
        payload = trace.factory.instant_action(
            "seerPrepareExternalDeparture",
            {},
            # This is a non-motion interlock release and must not sit behind an
            # existing HARD action/order.  NONE lets the Adapter execute the
            # charge/DO release immediately while the SQL bridge waits for DO5.
            blocking_type="NONE",
        )
        local_sender = getattr(sender, "local_sender", None)
        meta = {"source_user": "mssql", "confirmed": True, "source": "mssql-departure"}
        if local_sender is None:
            delivered, message = sender.send_exact("instantActions", payload, meta)
        else:
            delivered, message = local_sender.send_vda("instantActions", payload, meta)
            if delivered:
                trace.record(
                    "instantActions",
                    payload,
                    direction="MSSQL LOCAL VDA TX",
                    transport="MS-SQL → WebUI → localhost TCP → Adapter",
                )
        if not delivered:
            return False, str(message or "external departure prepare action was not delivered")
        return True, "자동/수동 충전 종료 + Charge DO/DO5 OFF 유지 요청 완료"
    except (OSError, RuntimeError, ValueError, ConnectionError, TypeError) as exc:
        return False, f"{type(exc).__name__}: {exc}"



def _sql_bridge_release_external_move(web, robot_key: str) -> tuple[bool, str]:
    """Release the Adapter Auto Charge hold after the SQL completion pulse ends."""

    key = str(robot_key or "").strip()
    if not key:
        return False, "SQL 설정에서 제어할 AMR을 선택하세요"
    spec = getattr(web, "_specs", {}).get(key)
    if spec is None or getattr(spec, "manufacturer", "") != "seer":
        return False, f"unknown SEER AMR: {key}"
    trace = (getattr(web, "_seer_vda_traces", {}) or {}).get(key)
    sender = (getattr(web, "_seer_vda_senders", {}) or {}).get(key)
    if trace is None or sender is None:
        return False, "SEER VDA5050 command transport is unavailable"
    try:
        payload = trace.factory.instant_action(
            "seerFinishExternalDeparture", {"only_if_sql_idle":True}, blocking_type="NONE"
        )
        local_sender = getattr(sender, "local_sender", None)
        meta = {"source_user": "mssql", "confirmed": True, "source": "mssql-complete-release"}
        if local_sender is None:
            delivered, message = sender.send_exact("instantActions", payload, meta)
        else:
            delivered, message = local_sender.send_vda("instantActions", payload, meta)
            if delivered:
                trace.record(
                    "instantActions", payload,
                    direction="MSSQL LOCAL VDA TX",
                    transport="MS-SQL → WebUI → localhost TCP → Adapter",
                )
        if not delivered:
            return False, str(message or "external move release action was not delivered")
        return True, "Daekhon 완료 Handshake 종료 · Auto Charge 재개 허용 요청 완료"
    except (OSError, RuntimeError, ValueError, ConnectionError, TypeError) as exc:
        return False, f"{type(exc).__name__}: {exc}"

def _sql_bridge_cancel_order(web, robot_key: str) -> tuple[bool, str]:
    """Cancel the currently active SQL-issued VDA order on the selected AMR."""

    key = str(robot_key or "").strip()
    if not key:
        return False, "SQL 설정에서 제어할 AMR을 선택하세요"
    spec = getattr(web, "_specs", {}).get(key)
    if spec is None or getattr(spec, "manufacturer", "") != "seer":
        return False, f"unknown SEER AMR: {key}"
    trace = (getattr(web, "_seer_vda_traces", {}) or {}).get(key)
    sender = (getattr(web, "_seer_vda_senders", {}) or {}).get(key)
    if trace is None or sender is None:
        return False, "SEER VDA5050 command transport is unavailable"
    try:
        # VDA5050 v3 instant actions must use blockingType NONE.
        # HARD is rejected by this project's Adapter before cancelOrder runs,
        # which can leave the AMR moving after Daekhon's 동작 취소.
        payload = trace.factory.instant_action(
            "cancelOrder",
            {},
            blocking_type="NONE",
        )
        local_sender = getattr(sender, "local_sender", None)
        meta = {"source_user": "mssql", "confirmed": True, "source": "mssql-cancel"}
        if local_sender is None:
            delivered, message = sender.send_exact("instantActions", payload, meta)
        else:
            delivered, message = local_sender.send_vda("instantActions", payload, meta)
            if delivered:
                trace.record(
                    "instantActions",
                    payload,
                    direction="MSSQL LOCAL VDA TX",
                    transport="MS-SQL → WebUI → localhost TCP → Adapter",
                )
        if not delivered:
            return False, str(message or "cancelOrder was not delivered")
        return True, str(message or "cancelOrder delivered")
    except (OSError, RuntimeError, ValueError, ConnectionError, TypeError) as exc:
        return False, f"{type(exc).__name__}: {exc}"


_AUTO_CHARGE_SETTING_FIELDS = (
    "auto_charge_enabled",
    "charger_auto_restore_enabled",
    "charger_ip",
    "auto_charge_mode",
    "dock_charge_landmark",
    "dock_charge_mode",
    "post_charge_push_distance_mm",
    "post_charge_target_dz_mm",
    "post_charge_push_speed_mps",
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
)

def _post_charge_target_dz_from_form(form: Mapping[str, object]) -> float:
    target = float(form.get("post_charge_target_dz_mm", -19.5))
    if not math.isfinite(target) or not -100.0 <= target <= 0.0:
        raise ValueError("DO2 ON 후 정지 목표 ΔZ는 -100~0 mm로 설정하세요")
    return target


def _post_charge_push_speed_from_form(form: Mapping[str, object]) -> float:
    """UI uses mm/s; action/configuration values use m/s."""
    if "post_charge_push_speed_mmps" in form:
        speed = float(form["post_charge_push_speed_mmps"]) / 1000.0
    else:
        speed = float(form.get("post_charge_push_speed_mps", 0.02))
    if not math.isfinite(speed) or not 0.001 <= speed <= 0.02:
        raise ValueError("DO2 ON 후 전진 속도는 1~20 mm/s로 설정하세요")
    return speed


def _normalize_auto_charge_settings(raw: Mapping[str, object]) -> dict[str, object]:
    cfg = AutoChargeConfig(
        enabled=bool(raw.get("auto_charge_enabled", False)),
        charger_auto_restore_enabled=bool(raw.get("charger_auto_restore_enabled", False)),
        charger_ip=str(raw.get("charger_ip", "") or "").strip(),
        mode="dock_charge",
        dock_charge_landmark=str(raw.get("dock_charge_landmark", "LM1") or "LM1").strip(),
        dock_charge_mode=(str(raw.get("dock_charge_mode", "")) if str(raw.get("dock_charge_mode", "")) in ("marker_pin_insert", "marker_two_stage", "marker_reapproach", "marker_heading_align") else "marker_charge_creep"),
        post_charge_push_distance_mm=float(raw.get("post_charge_push_distance_mm", 2.0)),
        post_charge_target_dz_mm=float(raw.get("post_charge_target_dz_mm", -19.5)),
        post_charge_push_speed_mps=float(raw.get("post_charge_push_speed_mps", 0.02)),
        charge_cp=str(raw.get("charge_cp", "CP1") or "CP1").strip(),
        low_soc=float(raw.get("low_soc", 70.0)),
        high_soc=float(raw.get("high_soc", 80.0)),
        charge_do=2,
        docked_signal_do=int(raw.get("docked_signal_do", 5)),
        poll_interval_sec=float(raw.get("poll_interval_sec", 0.5)),
        dock_confirm_count=int(raw.get("dock_confirm_count", 3)),
        reconnect_delay_sec=float(raw.get("reconnect_delay_sec", 3.0)),
        terminal_status_timeout_sec=float(raw.get("terminal_status_timeout_sec", 3.0)),
        dock_position_tolerance_mm=float(raw.get("dock_position_tolerance_mm", 3.0)),
        dock_angle_tolerance_deg=float(raw.get("dock_angle_tolerance_deg", 0.3)),
        dock_release_position_tolerance_mm=float(raw.get("dock_release_position_tolerance_mm", 15.0)),
        dock_release_angle_tolerance_deg=float(raw.get("dock_release_angle_tolerance_deg", 1.0)),
        post_push_enabled=bool(raw.get("post_push_enabled", False)),
        post_push_distance_mm=float(raw.get("post_push_distance_mm", 20.0)),
        post_push_speed_mps=float(raw.get("post_push_speed_mps", 0.02)),
    )
    return {
        "auto_charge_enabled": bool(cfg.enabled),
        "charger_auto_restore_enabled": bool(cfg.charger_auto_restore_enabled),
        "charger_ip": cfg.charger_ip,
        "auto_charge_mode": cfg.mode,
        "dock_charge_landmark": cfg.dock_charge_landmark,
        "dock_charge_mode": cfg.dock_charge_mode,
        "post_charge_push_distance_mm": float(cfg.post_charge_push_distance_mm),
        "post_charge_target_dz_mm": float(cfg.post_charge_target_dz_mm),
        "post_charge_push_speed_mps": float(cfg.post_charge_push_speed_mps),
        "charge_cp": cfg.charge_cp,
        "low_soc": float(cfg.low_soc),
        "high_soc": float(cfg.high_soc),
        "charge_do": int(cfg.charge_do),
        "docked_signal_do": int(cfg.docked_signal_do),
        "poll_interval_sec": float(cfg.poll_interval_sec),
        "dock_confirm_count": int(cfg.dock_confirm_count),
        "reconnect_delay_sec": float(cfg.reconnect_delay_sec),
        "terminal_status_timeout_sec": float(cfg.terminal_status_timeout_sec),
        "dock_position_tolerance_mm": float(cfg.dock_position_tolerance_mm),
        "dock_angle_tolerance_deg": float(cfg.dock_angle_tolerance_deg),
        "dock_release_position_tolerance_mm": float(cfg.dock_release_position_tolerance_mm),
        "dock_release_angle_tolerance_deg": float(cfg.dock_release_angle_tolerance_deg),
        "post_push_enabled": bool(cfg.post_push_enabled),
        "post_push_sql_enabled": bool(raw.get("post_push_sql_enabled", raw.get("post_push_enabled", False))),
        "post_push_path_nav_enabled": bool(raw.get("post_push_path_nav_enabled", False)),
        "post_push_distance_mm": float(cfg.post_push_distance_mm),
        "post_push_speed_mps": float(cfg.post_push_speed_mps),
    }


def _apply_auto_charge_attributes(member, settings: Mapping[str, object]) -> None:
    for name in _AUTO_CHARGE_SETTING_FIELDS:
        if name in settings:
            setattr(member, name, settings[name])


def _refresh_auto_charge_binding(web, key: str, member) -> None:
    bindings = getattr(web, "_seer_member_bindings", {}) or {}
    binding = dict(bindings.get(key, {}) or {})
    for name in _AUTO_CHARGE_SETTING_FIELDS:
        binding[name] = getattr(member, name)
    bindings[key] = binding
    web._seer_member_bindings = bindings




def _reserve_recipe_action_id(recipe_path: Path, recipe_name: str) -> str:
    """Return ``<Recipe>-<execution count>`` and persist the next count.

    The counter lives beside that AMR's member-local ``recipes.hcl`` so two
    robots running a Recipe with the same name do not share execution counts.
    Counter reservation happens before VDA5050 delivery to keep Action IDs
    unique even if a transport error occurs after the command was accepted.
    """

    name = str(recipe_name or "").strip()
    if not name:
        raise ValueError("Recipe name is required for Action ID allocation")
    counter_path = Path(recipe_path).parent / _RECIPE_ACTION_COUNTER_FILE
    with _RECIPE_ACTION_COUNTER_LOCK:
        counts = {}
        try:
            raw = json.loads(counter_path.read_text(encoding="utf-8"))
            if isinstance(raw, dict) and isinstance(raw.get("counts"), dict):
                counts = dict(raw["counts"])
        except (OSError, ValueError, json.JSONDecodeError):
            counts = {}
        try:
            previous = max(0, int(counts.get(name, 0) or 0))
        except (TypeError, ValueError):
            previous = 0
        execution_count = previous + 1
        counts[name] = execution_count
        counter_path.parent.mkdir(parents=True, exist_ok=True)
        tmp = counter_path.with_suffix(counter_path.suffix + ".tmp")
        tmp.write_text(
            json.dumps({"schema": 1, "counts": counts}, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8",
        )
        tmp.replace(counter_path)
    return f"{name}-{execution_count:03d}"


def _wait_tcp_ready(host: str, port: int, timeout: float = 8.0) -> bool:
    """Wait until one AMR Adapter localhost control socket is accepting TCP.

    Recipe save/delete restarts only the selected Adapter.  Returning control to
    the Builder before that socket is listening creates a race where the user
    presses Run and the command is lost as "adapter offline".
    """

    deadline = time.monotonic() + max(0.1, float(timeout))
    while time.monotonic() < deadline:
        try:
            with socket.create_connection((str(host), int(port)), timeout=0.25):
                return True
        except OSError:
            time.sleep(0.10)
    return False


def _send_selected_builder_action(
    web,
    robot_key: str,
    action_type: str,
    *,
    source_user: str = "seer",
    parameters: Optional[Mapping[str, object]] = None,
) -> Tuple[bool, str]:
    """Send a Block Builder control to exactly one selected AMR.

    This deliberately bypasses the generic dashboard action lookup.  The
    Builder owns an AMR-specific recipes.hcl, so its Run button must validate
    that exact file and then use that AMR's own VDA factory + sender.  This
    prevents a stale dashboard spec or another AMR's recipe registry from
    hijacking the Builder execution target.
    """

    key = str(robot_key or "").strip()
    action = str(action_type or "").strip()
    if not key:
        return False, "실행할 SEER AMR을 선택하세요."
    sender = (getattr(web, "_seer_vda_senders", {}) or {}).get(key)
    trace = (getattr(web, "_seer_vda_traces", {}) or {}).get(key)
    if sender is None or trace is None:
        return False, "선택한 AMR의 VDA5050 전송 채널이 없습니다."

    builder_controls = {
        "startPause",
        "stopPause",
        "seerCancelActiveAction",
        "seerResetActionErrors",
    }
    recipe_path = None
    if action not in builder_controls:
        recipe_path = (getattr(web, "_seer_recipe_paths", {}) or {}).get(key)
        if recipe_path is None:
            return False, "선택한 AMR의 Recipe 파일을 찾을 수 없습니다."
        try:
            names = managed_recipe_names(Path(recipe_path).read_text(encoding="utf-8"))
        except OSError as exc:
            return False, f"Recipe 파일을 읽을 수 없습니다: {exc}"
        if action not in names:
            return False, f"{action} Recipe는 선택한 AMR에 저장되어 있지 않습니다."

    # Local VDA5050 is the normal Builder transport.  A Recipe save/delete can
    # restart only this member, so wait for that exact member's control socket
    # before sending once.  We do not retry after send() because a timeout after
    # delivery could otherwise execute a motion Action twice.
    if getattr(sender, "mode", "local") == "local":
        local = getattr(sender, "local_sender", None)
        host = str(getattr(local, "host", "127.0.0.1") or "127.0.0.1")
        port = int(getattr(local, "port", 0) or 0)
        if port <= 0 or not _wait_tcp_ready(host, port, timeout=8.0):
            return False, "선택한 AMR Adapter 제어 채널이 아직 준비되지 않았습니다."

    action_id = (
        _reserve_recipe_action_id(Path(recipe_path), action)
        if recipe_path is not None
        else None
    )
    payload = trace.factory.instant_action(
        action,
        parameters,
        action_id=action_id,
    )
    delivered, message = sender.send(
        payload,
        {
            "source_user": str(source_user or "seer"),
            "confirmed": True,
            "source": "block-builder",
            "created_at": time.time(),
        },
    )
    return bool(delivered), str(message or ("delivered" if delivered else "rejected"))


def _read_builder_runtime(robot_key: str) -> dict:
    runtime_path = _SEER_MAP_VIEWS.get(str(robot_key or ""), {}).get("block_runtime_path")
    if runtime_path is None:
        return {}
    try:
        value = json.loads(Path(runtime_path).read_text(encoding="utf-8"))
    except (OSError, ValueError, json.JSONDecodeError):
        return {}
    return dict(value) if isinstance(value, dict) else {}


def _load_amr_nicknames(path: Path) -> dict[str, str]:
    try:
        raw = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError, json.JSONDecodeError):
        return {}
    if not isinstance(raw, dict):
        return {}
    result = {}
    for ip, nickname in raw.items():
        ip_text = str(ip or "").strip()
        name_text = str(nickname or "").strip()
        if ip_text and name_text:
            result[ip_text] = name_text[:40]
    return result


def _save_amr_nicknames(path: Path, nicknames: dict[str, str]) -> None:
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        str(ip): str(name)[:40]
        for ip, name in sorted(nicknames.items())
        if str(ip).strip() and str(name).strip()
    }
    tmp = target.with_suffix(target.suffix + ".tmp")
    tmp.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    tmp.replace(target)


def _seer_nickname_ip_label(spec) -> str:
    """Operator-facing AMR label: nickname/display name plus the actual controller IP."""

    nickname = str(
        getattr(spec, "display_name", "")
        or getattr(spec, "serial", "")
        or "SEER"
    ).strip()
    ip = str(getattr(spec, "vehicle_host", "") or "").strip()
    if ip and ip not in nickname:
        return f"{nickname} - {ip}"
    return nickname or ip or "SEER"


def _build_vda_trace(config, runtime_dir: Path) -> Vda5050TraceStore:
    return Vda5050TraceStore(
        Vda5050Identity(
            serial_number=str(config.vehicle.serial_number),
            manufacturer=str(config.vehicle.manufacturer),
            interface=str(config.mqtt_broker.vda_interface),
            topic_version=str(config.vehicle.vda_version),
            message_version=str(config.vehicle.vda_full_version),
        ),
        host=str(config.mqtt_broker.host),
        port=int(config.mqtt_broker.port),
        history_path=Path(runtime_dir) / "vda5050-trace.jsonl",
    )


_SQL_MANUAL_GUARD_JS = r"""
<script id="seer-sql-manual-guard">
(function(){
  if(window.__seerSqlManualGuardInstalled) return;
  window.__seerSqlManualGuardInstalled=true;
  var sqlEnabled=false, sqlConnected=false, lastPoll=0;
  function poll(){
    lastPoll=Date.now();
    fetch('/sql/status.json?_t='+lastPoll,{cache:'no-store',credentials:'same-origin'})
      .then(function(r){return r.ok?r.json():Promise.reject();})
      .then(function(p){sqlEnabled=!!(p&&p.enabled);sqlConnected=!!(p&&p.connected);})
      .catch(function(){});
  }
  function isRobotControlForm(form){
    if(!form||!form.action) return false;
    var path=''; try{path=new URL(form.action,window.location.href).pathname;}catch(_e){return false;}
    if(path==='/sql'||path==='/seer/auto-charge'||path==='/seer/mqtt-settings'||path==='/seer/nickname'||path==='/seer/map-refresh'||path==='/seer/docking/profile'||path==='/seer/docking/calibration'||path==='/seer/docking/model-upload') return false;
    if(/^\/adapter\/[^/]+\/(action|manual)$/.test(path)) return true;
    if(path==='/recipe-builder/action'||path==='/seer/docking/action'||path==='/seer/docking/calibration/manual'||path==='/vda5050') return true;
    return false;
  }
  function addDisconnectFlag(form){
    var h=form.querySelector('input[name="sql_disconnect_confirmed"]');
    if(!h){h=document.createElement('input');h.type='hidden';h.name='sql_disconnect_confirmed';form.appendChild(h);}
    h.value='1';
  }
  function confirmDisconnect(){
    if(!sqlEnabled) return {allow:true,disconnect:false};
    var ok=window.confirm('현재 SQL 자동제어가 연결 중입니다.\n\nSQL 연결을 먼저 끊고 이 수동 명령을 AMR에 보낼까요?');
    if(!ok) return {allow:false,disconnect:false};
    sqlEnabled=false; sqlConnected=false;
    return {allow:true,disconnect:true};
  }
  window.__seerSqlManualGuard=function(){ return confirmDisconnect(); };
  document.addEventListener('submit',function(ev){
    var form=ev.target;
    if(!isRobotControlForm(form)) return;
    var actionInput=form.querySelector('input[name="action_type"]');
    if(actionInput&&['seerEmergencySwitch','seerStartCharging'].includes(String(actionInput.value||''))) return;
    if(form.querySelector('input[name="sql_disconnect_confirmed"][value="1"]')) return;
    if(!sqlEnabled) return;
    var result=confirmDisconnect();
    if(!result.allow){ev.preventDefault();ev.stopImmediatePropagation();return;}
    if(result.disconnect) addDisconnectFlag(form);
  },true);
  poll(); window.setInterval(poll,500);
})();
</script>
"""

_SEER_AWARE_JOG_JS = """
<script>
(function(){
  if(window.__amrJog) return; window.__amrJog=true;
  var beat=null, pressed={}, pointerDir=null, moving=false, lastPayloadKey='', inFlight=false, queued=null, lastSettingsRoot=null;
  var armLatched=false, armIdleTimer=null, ARM_IDLE_MS=30000, HEARTBEAT_MS=250, drainWaiters=[];
  function root(){ return document.querySelector('.manual'); }
  function speedStorageKey(r){ return 'seer-manual-speed:'+String((r&&r.getAttribute('data-key'))||'default'); }
  function armInput(r){ return r&&r.querySelector('input[name="manual_armed"]'); }
  function armed(){ var r=root(), input=armInput(r); return !!(input&&input.checked&&armLatched); }
  function clearArmIdleTimer(){ if(armIdleTimer){clearTimeout(armIdleTimer);armIdleTimer=null;} }
  function syncArmUi(r){
    if(!r) return;
    var input=armInput(r), enabled=!!(input&&input.checked&&armLatched);
    if(input&&input.checked!==enabled) input.checked=enabled;
    r.classList.toggle('is-jog-armed',enabled);
    r.querySelectorAll('.jog-btn[data-dir]').forEach(function(button){button.disabled=!enabled;});
    var label=r.querySelector('[data-jog-arm-state]');
    if(label) label.textContent=enabled?'수동조작 ON':'수동조작 OFF';
  }
  function restoreArmState(r){
    var input=armInput(r); if(!input) return;
    input.checked=!!armLatched;
    syncArmUi(r);
  }
  function scheduleArmIdle(){
    clearArmIdleTimer();
    if(!armLatched||moving||Object.keys(pressed).length) return;
    armIdleTimer=setTimeout(function(){disarmManual('idle');},ARM_IDLE_MS);
  }
  function touchArmActivity(){ if(armLatched) scheduleArmIdle(); }
  function disarmManual(_reason){
    clearArmIdleTimer();
    stopAll();
    armLatched=false;
    var r=root(), input=armInput(r);
    if(input) input.checked=false;
    syncArmUi(r);
  }
  function saveSpeedValues(r){
    if(!r||r.getAttribute('data-seer')!=='1') return;
    var linear=r.querySelector('input[name="linear_speed"]');
    var angular=r.querySelector('input[name="angular_speed_deg"]');
    if(!linear||!angular) return;
    /* Save the raw strings too. An empty field is a valid editing state and
       must not be replaced by the previous value during a live-card refresh. */
    try{ localStorage.setItem(speedStorageKey(r),JSON.stringify({linear:String(linear.value),angular:String(angular.value)})); }catch(_error){}
  }
  function restoreSpeedValues(r){
    if(!r||r.getAttribute('data-seer')!=='1') return;
    var linear=r.querySelector('input[name="linear_speed"]');
    var angular=r.querySelector('input[name="angular_speed_deg"]');
    if(!linear||!angular) return;
    if(document.activeElement===linear||document.activeElement===angular) return;
    try{
      var raw=localStorage.getItem(speedStorageKey(r)); if(!raw) return;
      var saved=JSON.parse(raw)||{};
      if(typeof saved.linear==='string'||typeof saved.linear==='number') linear.value=String(saved.linear);
      if(typeof saved.angular==='string'||typeof saved.angular==='number') angular.value=String(saved.angular);
    }catch(_error){}
  }
  function restoreCurrentSettings(){ var r=root(); if(!r) return; lastSettingsRoot=r; restoreArmState(r); restoreSpeedValues(r); }
  function finiteInput(el, low, high){
    if(!el||String(el.value).trim()==='') return null;
    var value=parseFloat(el.value); if(!Number.isFinite(value)) return null;
    return Math.max(low,Math.min(high,value));
  }
  function rawSend(job){
    if(!job) return Promise.resolve();
    if(job.type!=='manualStop'&&!armed()) return Promise.resolve();
    var guard=(window.__seerSqlManualGuard?window.__seerSqlManualGuard():{allow:true,disconnect:false});
    if(!guard||!guard.allow) return Promise.resolve();
    var b=new URLSearchParams();
    b.set('csrf_token',job.csrf||''); b.set('action_type',job.type); b.set('confirm','on');
    b.set('armed','on');
    if(guard.disconnect) b.set('sql_disconnect_confirmed','1');
    if(job.extra){ for(var k in job.extra) b.set(k,job.extra[k]); }
    return fetch('/adapter/'+encodeURIComponent(job.key||'').replace(/%3A/gi, ':')+'/manual',
      {method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:b.toString()}).then(function(response){
        if(!response.ok) throw new Error('manual control HTTP '+response.status);
        return response;
      });
  }
  function resolveDrainWaiters(){
    if(inFlight||queued) return;
    var waiters=drainWaiters.splice(0,drainWaiters.length);
    waiters.forEach(function(resolve){try{resolve();}catch(_error){}});
  }
  function flushSend(){
    if(inFlight||!queued){resolveDrainWaiters();return;}
    var job=queued; queued=null; inFlight=true;
    Promise.resolve(rawSend(job)).catch(function(error){
      try{console.warn('[SEER manual control]',error);}catch(_ignore){}
    }).finally(function(){
      inFlight=false; if(queued) flushSend(); else resolveDrainWaiters();
    });
  }
  function send(type,extra){
    var r=root(); if(!r) return;
    var c=document.getElementById('mc-csrf');
    queued={
      key:String(r.getAttribute('data-key')||''),
      csrf:c?String(c.value||''):'',
      type:type,
      extra:extra||null
    };
    flushSend();
  }
  function drainSends(){
    if(!inFlight&&!queued) return Promise.resolve();
    return new Promise(function(resolve){drainWaiters.push(resolve);});
  }
  function speedValues(){
    var r=root(); if(!r||!armed()) return null;
    var isSeer=r.getAttribute('data-seer')==='1';
    var TRANS=parseFloat(r.getAttribute('data-trans'))||(isSeer?0.05:200);
    var ROT=parseFloat(r.getAttribute('data-rot'))||(isSeer?5:30);
    var SPEED=parseFloat(r.getAttribute('data-speed'))||(isSeer?0.05:200);
    if(isSeer){
      var linear=r.querySelector('input[name="linear_speed"]');
      var angular=r.querySelector('input[name="angular_speed_deg"]');
      TRANS=finiteInput(linear,parseFloat(linear.min)||0.01,parseFloat(linear.max)||0.5);
      ROT=finiteInput(angular,parseFloat(angular.min)||1,parseFloat(angular.max)||60);
      if(TRANS===null||ROT===null) return null;
      SPEED=TRANS;
    }else{
      var speedEl=r.querySelector('input[name="speed"]'); SPEED=parseFloat(speedEl&&speedEl.value)||SPEED;
    }
    return {trans:TRANS,rot:ROT,speed:SPEED};
  }
  function desiredPayload(){
    var values=speedValues(); if(!values) return null;
    var forward=(pressed.up?1:0)-(pressed.down?1:0);
    var turn=(pressed.left?1:0)-(pressed.right?1:0);
    return {trans:forward*values.trans,rot:turn*values.rot,speed:values.speed,lat:0};
  }
  function ensureBeat(){ if(beat) return; beat=setInterval(function(){ if(moving) applyMotion(true); },HEARTBEAT_MS); }
  function clearBeat(){ if(beat){clearInterval(beat);beat=null;} }
  function applyMotion(force){
    var payload=desiredPayload();
    if(!payload){ if(moving) stopAll(); return; }
    var active=Math.abs(payload.trans)>1e-12||Math.abs(payload.rot)>1e-12||Math.abs(payload.lat)>1e-12;
    if(!active){
      if(moving){ send('manualStop'); moving=false; lastPayloadKey=''; }
      clearBeat(); scheduleArmIdle(); return;
    }
    clearArmIdleTimer();
    var key=[payload.trans,payload.rot,payload.speed,payload.lat].join('|');
    if(force||!moving||key!==lastPayloadKey) send('manualDrive',payload);
    moving=true; lastPayloadKey=key; ensureBeat();
  }
  function pressDir(d){ if(!d||!armed()) return; touchArmActivity(); pressed[d]=true; applyMotion(false); }
  function releaseDir(d){ if(!d) return; delete pressed[d]; applyMotion(false); }
  function stopAll(){
    pressed={}; pointerDir=null; clearBeat();
    if(moving||lastPayloadKey){ send('manualStop'); }
    moving=false; lastPayloadKey='';
  }
  function beforeAutonomousCommand(){
    var hadManualSession=!!(armLatched||moving||lastPayloadKey||inFlight||queued||Object.keys(pressed).length);
    if(!hadManualSession) return Promise.resolve();
    clearArmIdleTimer();
    pressed={}; pointerDir=null; clearBeat(); moving=false; lastPayloadKey='';
    armLatched=false;
    var r=root(), input=armInput(r); if(input) input.checked=false; syncArmUi(r);
    /* Always put one final manualStop after the newest heartbeat, then wait for
       its HTTP/local-control acknowledgement before an autonomous order may be
       submitted. This prevents a late stop/watchdog from cancelling the new
       Path Nav task on a slow SEER link. */
    send('manualStop');
    return drainSends();
  }
  window.__seerBeforeAutonomousCommand=beforeAutonomousCommand;
  function dirOf(t){var el=t&&t.closest?t.closest('.jog-btn[data-dir]'):null;return el?el.getAttribute('data-dir'):null;}
  document.addEventListener('mousedown',function(e){var d=dirOf(e.target);if(d){e.preventDefault();pointerDir=d;pressDir(d);}});
  document.addEventListener('mouseup',function(){if(pointerDir){var d=pointerDir;pointerDir=null;releaseDir(d);}});
  document.addEventListener('touchstart',function(e){var d=dirOf(e.target);if(d){e.preventDefault();pointerDir=d;pressDir(d);}},{passive:false});
  document.addEventListener('touchend',function(){if(pointerDir){var d=pointerDir;pointerDir=null;releaseDir(d);}});
  document.addEventListener('click',function(e){if(e.target.closest&&e.target.closest('.jog-stop')){e.preventDefault();touchArmActivity();stopAll();}});
  document.addEventListener('input',function(e){
    var t=e.target;
    if(t&&t.matches&&t.matches('.manual input[name="linear_speed"],.manual input[name="angular_speed_deg"]')){saveSpeedValues(t.closest('.manual'));touchArmActivity();}
  });
  document.addEventListener('change',function(e){
    var t=e.target;
    if(t&&t.matches&&t.matches('.manual input[name="manual_armed"]')){
      var r=t.closest('.manual');
      armLatched=!!t.checked;
      if(armLatched) scheduleArmIdle(); else {clearArmIdleTimer();stopAll();}
      syncArmUi(r); return;
    }
    if(t&&t.matches&&t.matches('.manual input[name="linear_speed"],.manual input[name="angular_speed_deg"]')){saveSpeedValues(t.closest('.manual'));touchArmActivity();}
  });
  document.addEventListener('submit',function(e){
    var form=e.target;
    if(!form||!form.querySelector) return;
    var action=form.querySelector('input[name="action_type"]');
    if(!action||action.value!=='vdaOrderRoute') return;
    if(form.dataset.seerManualHandoffReady==='1'){
      delete form.dataset.seerManualHandoffReady;
      return;
    }
    var hadManualSession=!!(armLatched||moving||lastPayloadKey||inFlight||queued||Object.keys(pressed).length);
    if(!hadManualSession) return;
    e.preventDefault();
    e.stopImmediatePropagation();
    beforeAutonomousCommand().then(function(){
      form.dataset.seerManualHandoffReady='1';
      if(typeof form.requestSubmit==='function') form.requestSubmit();
      else form.submit();
    }).catch(function(error){
      try{console.warn('[SEER manual handoff]',error);}catch(_ignore){}
    });
  },true);
  var keys={ArrowUp:'up',ArrowDown:'down',ArrowLeft:'left',ArrowRight:'right'};
  document.addEventListener('keydown',function(e){var d=keys[e.key];if(d&&root()&&armed()){e.preventDefault();touchArmActivity();if(!pressed[d]) pressDir(d);}});
  document.addEventListener('keyup',function(e){var d=keys[e.key];if(d&&pressed[d]){e.preventDefault();releaseDir(d);}});
  /* Switching browser focus/tabs must not stop an AMR.  Only an actual page
     unload disarms manual control; keyup/STOP remain the normal immediate stop. */
  window.addEventListener('pagehide',function(){disarmManual('pagehide');});
  restoreCurrentSettings();
  if(window.MutationObserver){
    new MutationObserver(function(){
      var current=root();
      /* Live dashboard refresh may replace the manual-control card. Keep the
         in-memory arm latch only while the user stays on this same page. */
      if(current&&current!==lastSettingsRoot) restoreCurrentSettings();
    }).observe(document.documentElement,{childList:true,subtree:true});
  }
})();
</script>
"""

_SEER_EMERGENCY_INTERACTION_JS = r"""
(function(){
  if(window.__seerEmergencyUiInstalled) return;
  window.__seerEmergencyUiInstalled=true;
  function emergencyForm(target){
    return target&&target.closest?target.closest('form[data-seer-estop-form]'):null;
  }
  function restoreViewport(x,y){
    window.requestAnimationFrame(function(){
      window.scrollTo(x,y);
      window.requestAnimationFrame(function(){window.scrollTo(x,y);});
    });
  }
  document.addEventListener('submit',function(event){
    var form=emergencyForm(event.target);
    if(!form) return;
    event.preventDefault();
    event.stopPropagation();
    if(window.__seerEmergencyPending) return;
    window.__seerEmergencyPending=true;
    var button=form.querySelector('button[type="submit"]');
    var help=form.querySelector('.estop-help');
    var scrollX=window.scrollX, scrollY=window.scrollY;
    if(button){button.disabled=true;button.setAttribute('aria-busy','true');}
    var body=new URLSearchParams();
    new FormData(form).forEach(function(value,name){body.append(name,String(value));});
    fetch(form.action,{method:'POST',credentials:'same-origin',redirect:'follow',cache:'no-store',
      headers:{'Content-Type':'application/x-www-form-urlencoded'},body:body.toString()})
      .then(function(response){
        if(!response.ok) throw new Error('HTTP '+response.status);
        return response.text();
      })
      .then(function(html){
        var nextDocument=new DOMParser().parseFromString(html,'text/html');
        var current=document.getElementById('content');
        var next=nextDocument.getElementById('content');
        if(!current||!next) throw new Error('응답 화면을 읽을 수 없습니다.');
        Array.prototype.slice.call(next.children).forEach(function(child){
          if(child.tagName==='P'&&child.classList.contains('ok')) child.remove();
        });
        current.innerHTML=next.innerHTML;
        current.querySelectorAll('[data-charger-status-19106-check]').forEach(function(btn){
          window.setTimeout(function(){if(document.contains(btn)&&!btn.disabled)btn.click();},300);
        });
        restoreViewport(scrollX,scrollY);
      })
      .catch(function(error){
        var message='비상정지 요청 실패 · '+String(error.message||error);
        if(help){help.textContent=message;help.style.color='#ff7b86';}
        if(button){button.title=message;}
        restoreViewport(scrollX,scrollY);
      })
      .finally(function(){
        window.__seerEmergencyPending=false;
        if(button&&document.contains(button)){
          button.disabled=false;button.removeAttribute('aria-busy');
        }
      });
  });
})();
"""


_SEER_PRESERVE_FORM_INTERACTION_JS = r"""
(function(){
  if(window.__seerPreserveFormsInstalled) return;
  window.__seerPreserveFormsInstalled=true;
  function managedForm(target){
    var form=target&&target.closest?target.closest('form'):null;
    if(!form||!form.closest('#content')) return null;
    if(String(form.getAttribute('method')||'get').toLowerCase()!=='post') return null;
    // Camera forms have their own asynchronous handlers. Handling them here
    // too would send the Action twice and replace their DOM/event listeners.
    if(form.matches('[data-seer-estop-form],[data-seer-map-nav-form],[data-seer-builder-save-form],[data-seer-builder-delete-form],[data-dock-async],[data-dock-cancel],[data-motor-recovery-form],#dock-marker-save-form')) return null;
    // Other camera settings use a normal page load, so both camera scripts
    // are rebound after saving settings rather than becoming inert innerHTML.
    if(window.location.pathname==='/camera') return null;
    if(form.target&&form.target.toLowerCase()!=='_self') return null;
    return form;
  }
  function restoreViewport(x,y){
    window.requestAnimationFrame(function(){
      window.scrollTo(x,y);
      window.requestAnimationFrame(function(){window.scrollTo(x,y);});
    });
  }
  function toast(message,isError){
    if(!message) return;
    var old=document.getElementById('seer-action-toast');
    if(old) old.remove();
    var notice=document.createElement('div');
    notice.id='seer-action-toast';
    notice.setAttribute('role',isError?'alert':'status');
    notice.textContent=message;
    notice.style.cssText='position:fixed;right:18px;bottom:18px;z-index:3000;'+
      'max-width:min(420px,calc(100vw - 36px));padding:11px 14px;border-radius:10px;'+
      'box-shadow:0 10px 30px rgba(0,0,0,.35);font-weight:700;'+
      (isError?'background:#b4232f;color:#fff;border:1px solid #ff7b86;':
        'background:#13795b;color:#fff;border:1px solid #46d7a4;');
    document.body.appendChild(notice);
    window.setTimeout(function(){if(notice.parentNode)notice.remove();},2600);
  }
  function detachFlash(next){
    var result={message:'',isError:false};
    Array.prototype.slice.call(next.children).forEach(function(child){
      var success=child.tagName==='P'&&child.classList.contains('ok');
      var failure=child.classList&&child.classList.contains('error-notice');
      if(!success&&!failure) return;
      if(!result.message) result.message=String(child.textContent||'').trim();
      result.isError=result.isError||failure;
      child.remove();
    });
    return result;
  }
  document.addEventListener('submit',async function(event){
    var form=managedForm(event.target);
    if(!form) return;
    event.preventDefault();
    if(window.__seerFormPending||form.dataset.seerSubmitting==='1') return;
    window.__seerFormPending=true;
    form.dataset.seerSubmitting='1';
    var submitter=event.submitter||null;
    if(form.classList.contains('autocharge-manual-form')){
      form.querySelectorAll('input[name="confirm_do2_on"]').forEach(function(el){el.remove();});
    }
    if(form.classList.contains('autocharge-manual-form')&&submitter&&submitter.value==='start_charge'){
      try{
        var doUrl='/seer/charger/do2-state?key='+encodeURIComponent(form.querySelector('input[name="key"]').value)+'&_t='+Date.now();
        var doResponse=await fetch(doUrl,{credentials:'same-origin',cache:'no-store'});
        var doData=await doResponse.json();
        if(!doResponse.ok||!doData.ok){
          throw new Error('AMR DO2 상태 조회 요청 실패: '+String(doData.error||'-'));
        }
        // An old API1013 WebUI cache must not prevent an operator-approved
        // live adapter query. Unknown state also requires explicit consent.
        if(!doData.do||!doData.do.known||doData.do.state!==true){
          var yes=window.confirm('수동 충전 시작 전 AMR DO2가 '+(doData.do&&doData.do.known?'OFF':'미확인')+'입니다.\n\nAMR API 1013으로 실제 상태를 새로 조회하고, OFF면 DO2를 ON으로 변경한 뒤 실제 ON 피드백을 확인할까요?');
          if(!yes){window.__seerFormPending=false;delete form.dataset.seerSubmitting;return;}
          var confirmed=document.createElement('input');confirmed.type='hidden';confirmed.name='confirm_do2_on';confirmed.value='true';form.appendChild(confirmed);
        }
      }catch(error){
        toast('충전 시작 차단 · '+String(error.message||error),true);
        window.__seerFormPending=false;delete form.dataset.seerSubmitting;return;
      }
    }
    var controls=Array.prototype.slice.call(
      form.querySelectorAll('button,input[type="submit"],input[type="image"]'));
    var scrollX=window.scrollX, scrollY=window.scrollY;
    controls.forEach(function(control){control.disabled=true;control.setAttribute('aria-busy','true');});
    var body=new URLSearchParams();
    new FormData(form).forEach(function(value,name){body.append(name,String(value));});
    if(submitter&&submitter.name&&!body.has(submitter.name)){
      body.append(submitter.name,String(submitter.value||''));
    }
    // Form fields named "action" override form.action with a RadioNodeList.
    // Read the literal HTML action attribute to avoid POST /object%20RadioNodeList.
    var postEndpoint=form.getAttribute('action')||window.location.pathname;
    fetch(postEndpoint,{method:'POST',credentials:'same-origin',redirect:'follow',cache:'no-store',
      headers:{'Content-Type':'application/x-www-form-urlencoded'},body:body.toString()})
      .then(async function(response){
        if(form.classList.contains('autocharge-manual-form')){
          var raw=await response.text(), data=null;
          try{data=JSON.parse(raw);}catch(_e){}
          if(!data||typeof data.ok!=='boolean'){
            throw new Error('WebUI 충전기 응답 형식 불일치: POST '+new URL(postEndpoint,window.location.href).pathname+
              ' → HTTP '+response.status+' / '+response.url+' / '+raw.slice(0,110));
          }
          if(!response.ok||!data.ok){
            var failCard=form.closest('.autocharge-card')||document;
            var failDetail=failCard.querySelector('[data-charger-control-detail]');
            if(failDetail)failDetail.textContent=JSON.stringify(data,null,2);
            var failResult=failCard.querySelector('[data-charger-manual-result]');
            var reason=(data.error_origin==='WEBUI_SAFETY_INTERLOCK')
              ?'WebUI 안전 차단 (충전기 19106에 명령 미전송)'
              :'충전기 통신/명령 실패';
            if(failResult)failResult.textContent=reason+' · '+String(data.block_code||'')+' · '+String(data.error||data.message||'unknown');
            throw new Error(reason+': HTTP '+response.status+' / '+String(data.error||data.message||'unknown'));
          }
          var label=form.closest('.autocharge-card');
          var detail=(label||document).querySelector('[data-charger-control-detail]');
          if(data.pending&&data.response_stage==='MODE3_STOP_REQUESTED'||data.pending&&data.response_stage==='CHARGE_STOP_REQUESTED'||data.pending&&data.response_stage==='CHARGE_START_REQUESTED'){
            if(detail)detail.textContent=JSON.stringify(data,null,2);
            var pendingResult=(label||document).querySelector('[data-charger-manual-result]');
            if(pendingResult)pendingResult.textContent=String(data.message||'카메라 3번 충전중단 접수 · 실제 정지 확인 대기');
            toast(String(data.message||'카메라 3번 충전중단 접수 · 실제 정지 확인 대기'),false);
            return null;
          }
          if(detail)detail.textContent=JSON.stringify({
            target_ip:data.charger_ip,port:data.port,action:data.action,
            request_header:data.request_header,request_bytes:data.request_bytes,
            request_hex:data.request_hex,request_json:data.request_json,
            tcp_connected_ms:data.tcp_connected_ms,request_sent_ms:data.request_sent_ms,
            elapsed_ms:data.elapsed_ms,timeout_s:data.response_timeout_s,
            stage:data.response_stage,protocol_recognized:data.protocol_recognized,
            response_header:data.response_header,response_bytes:data.response_bytes,
            response_hex:data.response_hex,response_json:data.response_json,ret_code:data.ret_code,
            roboshop_comparison:data.roboshop_comparison,
            readback_19106:data.readback_19106,sequence_steps:data.sequence_steps,
            acknowledged:data.acknowledged,verified:data.verified
          },null,2);
          var el=(label||document).querySelector('[data-charger-manual-result]');
          if(el)el.textContent=String(data.message||'명령 전송 결과 없음') +
            ' · ret_code='+String(data.ret_code===undefined||data.ret_code===null?'-':data.ret_code)+
            (data.ret_code===40002?' · 40002: 충전기 API 미수락(제조사 상세 정의 미확인) · 응답 원문은 아래 상세 진단 참조':'')+
            ' · 단계='+String(data.response_stage||'-')+
            ' · 전송='+String(Boolean(data.sent))+
            ' · API 수락='+String(Boolean(data.acknowledged))+
            ' · 장비 상태 검증='+String(Boolean(data.verified))+
            (data.protocol ? ' · 통신 방식='+String(data.protocol) : '')+
            (data.request_hex ? ' · 송신 hex='+String(data.request_hex).slice(0,256) : '')+
            (data.response_hex ? ' · 수신 hex='+String(data.response_hex).slice(0,256) : '')+
            (data.response_json ? ' · 응답 JSON='+JSON.stringify(data.response_json).slice(0,256) : '');
          var refreshStatus=(label||document).querySelector('[data-charger-status-19106-check]');
          if(refreshStatus)refreshStatus.click();
          toast(String(data.message||'ChargerApp 전송 상태'), !Boolean(data.acknowledged));
          return null;
        }
        if(!response.ok) throw new Error('HTTP '+response.status+' · 요청 POST '+new URL(postEndpoint,window.location.href).pathname+' · 응답 '+response.url);
        return response.text();
      })
      .then(function(html){
        if(html===null)return;
        var nextDocument=new DOMParser().parseFromString(html,'text/html');
        var current=document.getElementById('content');
        var next=nextDocument.getElementById('content');
        if(!current||!next) throw new Error('응답 화면을 읽을 수 없습니다.');
        var feedback=detachFlash(next);
        current.innerHTML=next.innerHTML;
        restoreViewport(scrollX,scrollY);
        toast(feedback.message,feedback.isError);
      })
      .catch(function(error){
        toast('요청 실패 · '+String(error.message||error),true);
        restoreViewport(scrollX,scrollY);
      })
      .finally(function(){
        window.__seerFormPending=false;
        if(document.contains(form)) delete form.dataset.seerSubmitting;
        controls.forEach(function(control){
          if(!document.contains(control)) return;
          control.disabled=false;control.removeAttribute('aria-busy');
        });
      });
  });
  document.addEventListener('click',async function(event){
    var btn=event.target&&event.target.closest?event.target.closest('[data-charger-control-probe]'):null;
    if(!btn)return;
    var card=btn.closest('.autocharge-card')||document;
    var output=card.querySelector('[data-charger-control-probe-result]');
    btn.disabled=true;
    if(output)output.textContent='19106 TCP 연결만 확인 중 (제어 명령 미전송)...';
    try{
      var url='/seer/charger/control-probe?key='+encodeURIComponent(btn.getAttribute('data-charger-key')||'')+'&_t='+Date.now();
      var r=await fetch(url,{credentials:'same-origin',cache:'no-store'});
      var data=await r.json();
      if(!r.ok||!data.ok)throw new Error(String(data.error||'HTTP '+r.status));
      var p=data.probe||{};
      if(output)output.textContent=String(p.stage||'-')+' · '+String(p.ip||'-')+':'+String(p.port||'-')+
         ' · 시간='+String(p.elapsed_ms)+'ms · '+String(p.error||p.note||'');
    }catch(error){if(output)output.textContent='진단 실패: '+String(error.message||error);}
    finally{btn.disabled=false;}
  });
  document.addEventListener('click',async function(event){
    var btn=event.target&&event.target.closest?event.target.closest('[data-charger-status-19106-check]'):null;
    if(!btn)return;
    var card=btn.closest('.autocharge-card')||document;
    var output=card.querySelector('[data-charger-status-19106-result]');
    var rawOutput=card.querySelector('[data-charger-status-19106-raw]');
    btn.disabled=true;
    if(output)output.textContent='19106 AppCharger/getStatus 조회 중 (제어 명령 없음)...';
    try{
      var url='/seer/charger/status-19106?key='+encodeURIComponent(btn.getAttribute('data-charger-key')||'')+'&_t='+Date.now();
      var response=await fetch(url,{credentials:'same-origin',cache:'no-store'});
      var raw=await response.text(),data=null;try{data=JSON.parse(raw);}catch(_e){}
      if(!data||!data.ok)throw new Error('HTTP '+response.status+' / '+String((data&&data.error)||raw.slice(0,160)));
      var st=data.status||{};
      var detailFields=card.querySelector('[data-charger-status-19106-fields]');
      var physical=st.status||((st.response_json||{}).status)||{};
      function showField(v){return (v===null||typeof v==='undefined')?'-':String(v);}
      if(output)output.textContent='19106 · '+String(st.response_stage||'-')+' · 상태 조회='+
        (st.read_success?'성공':'실패/불완전')+' · ret_code='+
        showField(st.ret_code)+' · 통신 '+showField(st.elapsed_ms)+'ms';
      var initStatus=(st.response_json||{}).init_status||{};
      var h=st.response_header||{};
      var headerMatch=(h.serial===0&&h.api_number===11001&&h.request_api_number===1001&&h.request_json_length===76);
      if(detailFields)detailFields.textContent=[
        '19106 충전기 상태',
        '  equipment_status : '+showField(physical.equipment_status),
        '  is_manual        : '+showField(physical.is_manual),
        '  is_auto          : '+showField(physical.is_auto),
        '  charging_mode    : '+showField(physical.charging_mode),
        '  output_current   : '+showField(physical.output_current)+' A',
        '  output_voltage   : '+showField(physical.output_voltage)+' V',
        'init_status (마지막 요청 상태)',
        '  manual_mode_switching : '+showField(initStatus.manual_mode_switching),
        '  start_charging        : '+showField(initStatus.start_charging),
        '  stop_charging         : '+showField(initStatus.stop_charging),
        '  line_charging         : '+showField(initStatus.line_charging),
        '  clean_up_mistakes     : '+showField(initStatus.clean_up_mistakes),
        'RoboShop 헤더 일치      : '+String(headerMatch)
      ].join('\n');
      if(rawOutput)rawOutput.textContent=JSON.stringify({
        request:st.request_json,request_header:st.request_header,request_hex:st.request_hex,
        roboshop_reference:st.roboshop_header_reference,
        previous_webui_number:st.previous_webui_request_serial,
        roboshop_header_fields_match:headerMatch,
        response_header:st.response_header,response:st.response_json,
        response_stage:st.response_stage,ret_code:st.ret_code,
        read_success:st.read_success,detail:st.detail
      },null,2);
    }catch(error){
      if(output)output.textContent='19106 상태 조회 실패: '+String(error.message||error);
      var detailFields=card.querySelector('[data-charger-status-19106-fields]');
      if(detailFields)detailFields.textContent='19106 상태 조회 실패 · 이전 상태값은 표시하지 않습니다.';
      if(rawOutput)rawOutput.textContent='통신/조회 실패: '+String(error.message||error);
    }finally{btn.disabled=false;}
  });
  document.addEventListener('click',async function(event){
    var btn=event.target&&event.target.closest?event.target.closest('[data-charger-route-check]'):null;
    if(!btn)return;
    var output=btn.parentElement&&btn.parentElement.querySelector('[data-charger-route-result]');
    btn.disabled=true;
    if(output)output.textContent='WebUI 라우트 확인 중...';
    try{
      var url='/seer/charger/route-check?_t='+Date.now();
      var response=await fetch(url,{credentials:'same-origin',cache:'no-store'});
      var raw=await response.text();
      var data=null;try{data=JSON.parse(raw);}catch(_e){}
      if(!response.ok||!data||!data.ok){
        if(output)output.textContent='라우트 오류: HTTP '+response.status+' / '+response.url;
        return;
      }
      if(output)output.textContent='라우트 OK · '+String(data.build||'-')+' · '+String(data.source||'-');
    }catch(error){
      if(output)output.textContent='서버 통신 실패: '+String(error.message||error);
    }finally{btn.disabled=false;}
  });
  document.querySelectorAll('[data-charger-status-19106-check]').forEach(function(btn){
    window.setTimeout(function(){if(document.contains(btn)&&!btn.disabled)btn.click();},700);
  });
  var initialContent=document.getElementById('content');
  if(initialContent){
    var initialFeedback=detachFlash(initialContent);
    toast(initialFeedback.message,initialFeedback.isError);
  }
  try{
    var cleanUrl=new URL(window.location.href);
    var changed=false;
    ['msg','err','act'].forEach(function(name){
      if(cleanUrl.searchParams.has(name)){cleanUrl.searchParams.delete(name);changed=true;}
    });
    if(changed) window.history.replaceState(null,'',cleanUrl);
  }catch(error){}
})();
"""


_SEER_IO_STYLE = """
<style>
.seer-io-page{display:grid;gap:16px}
.seer-io-help{display:flex;gap:14px;align-items:center;flex-wrap:wrap;color:var(--muted)}
.seer-io-legend{display:inline-flex;align-items:center;gap:6px}
.seer-io-dot{width:18px;height:18px;border-radius:50%;display:inline-block;background:#ef4444;box-shadow:inset 0 0 0 1px rgba(0,0,0,.1)}
.seer-io-dot.high{background:#16a34a}.seer-io-dot.invalid{background:#9ca3af}
.seer-io-section{display:grid;gap:10px}
.seer-io-section+.seer-io-section{margin-top:10px}
.seer-io-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(190px,1fr));gap:9px}
.seer-io-channel{min-width:0;border:1px solid var(--border);border-radius:var(--radius-md);background:var(--muted-surface);padding:10px;display:grid;gap:8px}
.seer-io-channel-head{display:flex;align-items:center;justify-content:space-between;gap:8px}
.seer-io-name{font-family:var(--font-mono);font-weight:700}.seer-io-source{color:var(--muted);font-size:11px}
.seer-io-value{display:flex;align-items:center;gap:8px;font-family:var(--font-mono);font-weight:700}
.seer-io-switch{min-width:78px;border:0;border-radius:999px;padding:3px 7px;background:#e5e7eb;color:#374151;display:inline-flex;align-items:center;justify-content:space-between;gap:7px}
.seer-io-switch.on{background:#0ea5e9;color:#fff}.seer-io-switch .thumb{width:22px;height:22px;border-radius:50%;background:#fff;box-shadow:0 1px 3px rgba(0,0,0,.28);order:-1}.seer-io-switch.on .thumb{order:1}
.seer-io-empty{padding:18px;border:1px dashed var(--border);border-radius:var(--radius-md);color:var(--muted)}
@media(max-width:640px){.seer-io-grid{grid-template-columns:1fr 1fr}.seer-io-channel{padding:8px}}
@media(max-width:430px){.seer-io-grid{grid-template-columns:1fr}}
</style>
"""


def _seer_io_channel_cards(
    render,
    *,
    kind: str,
    channels,
    spec_key: str,
    csrf: str,
    return_to: str,
) -> str:
    cards = []
    for channel in channels or ():
        if not isinstance(channel, dict):
            continue
        channel_id = channel.get("id", "?")
        source = str(channel.get("source", "normal") or "normal")
        valid = bool(channel.get("valid", True))
        status = bool(channel.get("status", False))
        dot_class = "invalid" if not valid else ("high" if status else "")
        value = "1" if status else "0"
        if kind == "DO" and valid:
            target = "false" if status else "true"
            switch_class = " on" if status else ""
            switch_text = "ON" if status else "OFF"
            control = (
                f'<form method="post" action="/adapter/{render.esc(spec_key)}/action">'
                f'{render._csrf_field(csrf)}{render._return_to_field(return_to)}'
                '<input type="hidden" name="action_type" value="seerSetDO">'
                f'<input type="hidden" name="id" value="{render.esc(channel_id)}">'
                f'<input type="hidden" name="status" value="{target}">'
                f'<button class="seer-io-switch{switch_class}" type="submit" role="switch" '
                f'aria-checked="{str(status).lower()}" aria-label="DO {render.esc(channel_id)} {switch_text}; 누르면 전환">'
                f'<span>{switch_text}</span><span class="thumb"></span></button></form>'
            )
        else:
            control = f'<span>{value}</span>' if valid else '<span>invalid</span>'
        cards.append(
            '<article class="seer-io-channel">'
            '<div class="seer-io-channel-head">'
            f'<span class="seer-io-name">{kind}{render.esc(channel_id)}</span>'
            f'<span class="seer-io-source">{render.esc(source)}</span></div>'
            f'<div class="seer-io-value"><span class="seer-io-dot {dot_class}"></span>'
            f'{control}</div></article>'
        )
    return (
        '<div class="seer-io-grid">' + "".join(cards) + "</div>"
        if cards
        else '<p class="seer-io-empty">채널 데이터가 없습니다.</p>'
    )


def _render_seer_io_page(render, specs, csrf: str, q: dict) -> str:
    try:
        refresh = max(0, int(q.get("refresh", "1")))
    except (TypeError, ValueError):
        refresh = 1

    specs = list(specs or ())
    selected_key = str(q.get("robot", "") or "").strip()
    selected_spec = next(
        (spec for spec in specs if str(getattr(spec, "key", "")) == selected_key),
        specs[0] if specs else None,
    )

    selector = ""
    if specs:
        links = []
        for spec in specs:
            key = str(getattr(spec, "key", "") or "")
            params = {"robot": key, "refresh": str(refresh)}
            href = "/io?" + urllib.parse.urlencode(params)
            selected = selected_spec is not None and key == selected_spec.key
            cls = "seer-io-robot is-current" if selected else "seer-io-robot"
            label = _seer_nickname_ip_label(spec)
            links.append(
                f'<a class="{cls}" href="{render.esc(href)}" '
                f'data-seer-amr-label-key="{render.esc(key)}" '
                f'aria-current="{"page" if selected else "false"}">'
                f'{render.esc(label)}</a>'
            )
        selector = (
            '<section class="panel seer-io-selector"><div class="panel-head"><div>'
            '<h2>AMR 선택</h2><p class="panel-desc">선택한 AMR의 DI/DO만 표시합니다.</p>'
            '</div></div><div class="panel-body"><nav class="seer-io-robot-list" '
            'aria-label="I/O AMR 선택">' + "".join(links) + "</nav></div></section>"
        )

    if selected_spec is None:
        robot_panel = '<p class="seer-io-empty">등록된 SEER AMR이 없습니다.</p>'
    else:
        spec = selected_spec
        return_to = (
            "/io?" + urllib.parse.urlencode(
                {"robot": str(spec.key), "refresh": str(refresh)}
            )
        )
        cache_path = _SEER_IO_VIEWS.get(getattr(spec, "key", ""))
        snapshot = SeerIOCache.read(cache_path) if cache_path is not None else None
        if snapshot is None:
            body = '<p class="seer-io-empty">API 1013 상태를 기다리는 중입니다.</p>'
            status_pill = '<span class="status warning">WAITING</span>'
        else:
            now = time.time()
            try:
                age = max(0.0, now - float(snapshot.get("updated_at", now)))
            except (TypeError, ValueError):
                age = 0.0
            fresh = age <= 3.0
            status_pill = (
                f'<span class="status {"success" if fresh else "warning"}">'
                f'{"LIVE" if fresh else "STALE"} · {age:.1f}s</span>'
            )
            error = str(snapshot.get("err_msg", "") or "")
            notice = (
                f'<p class="err">API 1013: {render.esc(error)}</p>' if error else ""
            )
            di_cards = _seer_io_channel_cards(
                render,
                kind="DI",
                channels=snapshot.get("DI", []),
                spec_key=spec.key,
                csrf=csrf,
                return_to=return_to,
            )
            do_cards = _seer_io_channel_cards(
                render,
                kind="DO",
                channels=snapshot.get("DO", []),
                spec_key=spec.key,
                csrf=csrf,
                return_to=return_to,
            )
            body = (
                f'{notice}<div class="seer-io-section"><h3>DI · Digital Input (조회 전용)</h3>'
                f'{di_cards}</div><div class="seer-io-section">'
                '<h3>DO · Digital Output (API 6001 ON/OFF)</h3>'
                f'{do_cards}</div>'
            )
        robot_panel = (
            '<section class="panel"><div class="panel-head"><div>'
            f'<h2 data-seer-amr-label-key="{render.esc(str(spec.key))}">{render.esc(_seer_nickname_ip_label(spec))}</h2>'
            f'<p class="panel-desc">{render.esc(spec.serial)} · 상태 API 1013</p>'
            f'</div>{status_pill}</div><div class="panel-body">{body}</div></section>'
        )

    extra_style = """
<style id="seer-io-selector-style">
.seer-io-robot-list{display:flex;gap:8px;flex-wrap:wrap}
.seer-io-robot{display:inline-flex;align-items:center;min-height:36px;padding:7px 12px;
 border:1px solid var(--border);border-radius:10px;background:var(--muted-surface);
 color:var(--text);font-weight:700;text-decoration:none}
.seer-io-robot:hover{border-color:#5aa8d6;background:#eef7ff}
.seer-io-robot.is-current{border-color:#1f78d1;background:#dbeeff;color:#0b3558!important;
 box-shadow:inset 0 0 0 1px rgba(31,120,209,.18)}
</style>
"""
    content = (
        f'{render._flash(q)}{_SEER_IO_STYLE}{extra_style}<div class="seer-io-page">'
        '<div><h1>SEER I/O</h1><p class="subtitle">DI는 장비 입력 상태이며 조회만 가능합니다. '
        'DO 스위치는 즉시 실제 출력 API 6001을 호출합니다.</p></div>'
        '<div class="seer-io-help">'
        '<span class="seer-io-legend"><span class="seer-io-dot high"></span>High · 1</span>'
        '<span class="seer-io-legend"><span class="seer-io-dot"></span>Low · 0</span>'
        '<span class="seer-io-legend"><span class="seer-io-dot invalid"></span>Invalid</span></div>'
        + selector + robot_panel + "</div>"
        + """<script id="seer-io-amr-label-sync">
(function(){async function sync(){try{var r=await fetch('/seer/amr-labels?_t='+Date.now(),{cache:'no-store'});if(!r.ok)return;var p=await r.json(),labels=(p&&p.labels)||{};document.querySelectorAll('[data-seer-amr-label-key]').forEach(function(n){var k=n.getAttribute('data-seer-amr-label-key');if(k&&labels[k])n.textContent=labels[k];});}catch(_error){}}sync();window.setInterval(sync,1000);})();
</script>"""
    )
    brand_title = (
        f"SEER I/O · {_seer_nickname_ip_label(selected_spec)}"
        if selected_spec is not None else "SEER I/O"
    )
    output = render.page(
        "SEER I/O",
        render._with_poll(content, refresh),
        current="/io",
        brand_title=brand_title,
    )
    return (
        _decorate_seer_selected_robot_nav(render, output, selected_spec)
        if selected_spec is not None
        else output
    )


def _charger_manual_last_message(key: str, snapshot=None) -> str:
    with _SEER_CHARGER_MANUAL_LOCK:
        item=dict(_SEER_CHARGER_MANUAL_LAST.get(str(key), {}))
    if item.get('pending') and item.get('response_stage')=='CHARGE_START_REQUESTED':
        for state in getattr(snapshot,'instant_action_states',()) or ():
            if not isinstance(state,Mapping) or state.get('actionId')!=item.get('action_id'):continue
            terminal=str(state.get('actionStatus','')).upper()
            if terminal not in {'FINISHED','FAILED'}:continue
            detail=str(state.get('resultDescription') or 'Adapter 처리 결과 수신')
            item.update(pending=False,response_stage='ADAPTER_'+terminal,
                message=('수동 충전 재시작 실패 · ' if terminal=='FAILED' else '수동 충전 요청 처리 · ')+detail)
            with _SEER_CHARGER_MANUAL_LOCK:
                current=_SEER_CHARGER_MANUAL_LAST.get(str(key),{})
                if current.get('action_id')==item.get('action_id'):_SEER_CHARGER_MANUAL_LAST[str(key)]=item
            break
    return str(item.get('message','아직 수동 요청 기록 없음'))


def _seer_auto_charge_live_status(web) -> dict:
    """Return operator-facing Auto Charge live values for 1 s WebUI polling."""

    from .charge_log_health import live_status as log_health_status
    bindings = getattr(web, "_seer_member_bindings", {}) or {}
    robots = {}
    for spec in web._specs.values():
        if getattr(spec, "manufacturer", "") != "seer":
            continue
        key = str(getattr(spec, "key", "") or "")
        binding = bindings.get(key, {}) if isinstance(bindings, Mapping) else {}
        dock_do = int(binding.get("docked_signal_do", 5))
        snapshot = web._monitor_snapshot(key)
        view = _SEER_MAP_VIEWS.get(key, {})
        controller_status = (
            read_controller_status_cache(view.get("controller_status_path"))
            if view.get("controller_status_path") is not None else None
        )
        controller_status = controller_status if isinstance(controller_status, Mapping) else {}
        direct_station = str(controller_status.get("current_station", "") or "-")
        decision_reason = str(controller_status.get("auto_charge_decision_reason", "") or "상태 확인 중")
        cycle_active = bool(controller_status.get("auto_charge_cycle_active", False))
        dock_reason = str(controller_status.get("auto_charge_dock_reason", "") or "상태 확인 중")
        dock_error = str(controller_status.get("auto_charge_dock_error", "") or "")
        dock_pose_text = str(controller_status.get("auto_charge_dock_pose_text", "") or "위치 수신 대기")
        post_push_status = str(controller_status.get("auto_charge_post_push_status", "") or "-")
        post_push_enabled = bool(binding.get("post_push_enabled", False))
        dock_charge_detail = controller_status.get("dock_charge")
        dock_charge_detail = dock_charge_detail if isinstance(dock_charge_detail, Mapping) else {}
        dock_latched = bool(controller_status.get("auto_charge_dock_latched", False))
        dock_cmd_state = controller_status.get("auto_charge_dock_signal_state")
        dock_actual_state = controller_status.get("auto_charge_dock_actual_do")
        if dock_actual_state is True:
            dock_state_text = f"DO{dock_do} ON (controller feedback)"
        elif dock_actual_state is False:
            dock_state_text = f"DO{dock_do} OFF (controller feedback)"
        elif dock_cmd_state is True or dock_latched:
            dock_state_text = f"DO{dock_do} ON requested / feedback waiting"
        elif dock_cmd_state is False:
            dock_state_text = f"DO{dock_do} OFF"
        else:
            dock_state_text = f"DO{dock_do} state unknown"

        if snapshot is None:
            battery_text = "-"
            charging_text = "확인 불가"
            point_text = "-"
            conn_text = "WAITING"
        else:
            battery = getattr(snapshot, "battery_soc", None)
            battery_text = "-" if battery is None else f"{float(battery):.1f}%"
            charging = getattr(snapshot, "charging", None)
            charging_text = "충전 중" if charging is True else "충전 아님" if charging is False else "확인 불가"
            point_text = str(getattr(snapshot, "last_node_id", "") or "-")
            conn_text = str(getattr(snapshot, "connection_state", "") or "-")

        read_only_status = dict(controller_status.get('auto_charge_read_only_status') or {})
        try:
            cache_age = max(0., time.time() - float(controller_status.get('updated_at', 0.)))
        except (TypeError, ValueError):
            cache_age = float('inf')
        for field, limit in (('do2', 5.), ('amr', 5.), ('charger', 25.)):
            sample = dict(read_only_status.get(field) or {})
            try:
                sample['fresh'] = bool(sample.get('fresh') and 0. <= float(sample.get('age_s', float('inf'))) + cache_age <= limit)
            except (TypeError, ValueError):
                sample['fresh'] = False
            read_only_status[field] = sample
        robots[key] = {
            "battery": battery_text,
            "charging": charging_text,
            "vda_point": point_text,
            "controller_station": direct_station,
            "dock_output": dock_state_text,
            "decision_reason": decision_reason,
            "soc_status": dict(controller_status.get('auto_charge_soc_status') or {}),
            "soc_warning": dict(controller_status.get('auto_charge_soc_warning') or {}),
            "discharge_alerts": dict(controller_status.get('discharge_alerts') or {}) if cache_age <= 15. else {},
            "charge_log_health": log_health_status(view.get("controller_status_path")),
            "last_charge_log_gap": dict(controller_status.get('auto_charge_last_log_gap') or {}),
            "adapter_recovery": getattr((getattr(web,"_controllers",{}) or {}).get(key),"recovery_status",{}),
            "last_charge_off": str(controller_status.get('auto_charge_last_off_text') or '기록 없음'),
            "live_charging": dict(controller_status.get('auto_charge_live_charging') or {}),
            "charge_read_only_status": read_only_status,
            "charge_watch_log": str(controller_status.get('auto_charge_watch_log') or ''),
            "charge_watch_log_error": str(controller_status.get('auto_charge_watch_log_error') or ''),
            "charge_watch_events": recent_charge_events(controller_status.get('auto_charge_watch_events') or []),
            "charge_summary_events": recent_reasons(controller_status.get('auto_charge_summary_events')
                or controller_status.get('auto_charge_watch_events') or []),
            "high_soc_watch": dict(controller_status.get('auto_charge_high_soc_watch') or {}),
            "effective_high_soc": controller_status.get('auto_charge_effective_high_soc'),
            "runtime_auto_charge_enabled": controller_status.get('auto_charge_enabled'),
            "effective_charge_cp": controller_status.get('auto_charge_cp'),
            "cp_location": dict(controller_status.get('auto_charge_cp_location') or {}),
            "charger_restore_status": str(controller_status.get('charger_auto_restore_status') or '대기 (상태 수신 전)'),
            "charger_departure": dict(controller_status.get('charger_departure_diagnostic') or {}),
            "dock_charge": dict(dock_charge_detail),
            "cycle_active": cycle_active,
            "dock_reason": dock_reason,
            "dock_error": dock_error,
            "dock_pose_text": dock_pose_text,
            "post_push_enabled": post_push_enabled,
            "post_push": post_push_status,
            "connection": conn_text,
            "charger_manual_result": _charger_manual_last_message(key,snapshot),
        }
    return {"ok": True, "robots": robots}


def _render_seer_auto_charge_page(web, render, q: dict) -> str:
    """Render per-AMR autonomous charging settings with live-save forms."""

    bindings = getattr(web, "_seer_member_bindings", {}) or {}
    specs = [
        spec for spec in web._specs.values()
        if getattr(spec, "manufacturer", "") == "seer"
    ]
    cards = []
    for spec in specs:
        key = str(getattr(spec, "key", "") or "")
        binding = bindings.get(key, {}) if isinstance(bindings, Mapping) else {}
        ip = str(binding.get("vehicle_ip", "") or getattr(spec, "vehicle_host", "") or "-")
        serial = str(binding.get("serial", "") or getattr(spec, "serial", "") or key)
        enabled = bool(binding.get("auto_charge_enabled", False))
        restore_enabled = bool(binding.get("charger_auto_restore_enabled", False))
        charger_ip = str(binding.get("charger_ip", "") or "").strip()
        # UI prefill for the currently identified pair. It is persisted only on Save.
        charger_ip_input = charger_ip or ("192.168.1.41" if ip == "192.168.1.40" else "")
        with _SEER_CHARGER_MANUAL_LOCK:
            manual_last = dict(_SEER_CHARGER_MANUAL_LAST.get(key, {}))
        manual_last_text = str(manual_last.get("message", "아직 수동 요청 기록 없음"))

        auto_charge_mode = str(binding.get("auto_charge_mode", "classic") or "classic")
        dock_charge_landmark = str(binding.get("dock_charge_landmark", "LM1") or "LM1")
        dock_charge_mode = str(binding.get("dock_charge_mode", "marker") or "marker")
        post_charge_push_distance_mm = float(binding.get("post_charge_push_distance_mm", 2.0))
        post_charge_target_dz_mm = float(binding.get("post_charge_target_dz_mm", -19.5))
        post_charge_push_speed_mmps = float(binding.get("post_charge_push_speed_mps", 0.02)) * 1000.0
        cp = str(binding.get("charge_cp", "CP1") or "CP1")
        low = float(binding.get("low_soc", 70.0))
        high = float(binding.get("high_soc", 80.0))
        charge_do = int(binding.get("charge_do", 2))
        dock_do = int(binding.get("docked_signal_do", 5))
        poll = float(binding.get("poll_interval_sec", 0.5))
        confirms = int(binding.get("dock_confirm_count", 3))
        reconnect = float(binding.get("reconnect_delay_sec", 3.0))
        terminal_timeout = float(binding.get("terminal_status_timeout_sec", 3.0))
        dock_pos_mm = float(binding.get("dock_position_tolerance_mm", 3.0))
        dock_angle_deg = float(binding.get("dock_angle_tolerance_deg", 0.3))
        release_pos_mm = float(binding.get("dock_release_position_tolerance_mm", 15.0))
        release_angle_deg = float(binding.get("dock_release_angle_tolerance_deg", 1.0))
        post_push_enabled = bool(binding.get("post_push_enabled", False))
        post_push_sql_enabled = bool(binding.get("post_push_sql_enabled", post_push_enabled))
        post_push_path_nav_enabled = bool(binding.get("post_push_path_nav_enabled", False))
        post_push_distance_mm = float(binding.get("post_push_distance_mm", 20.0))
        post_push_speed_mps = float(binding.get("post_push_speed_mps", 0.02))

        snapshot = web._monitor_snapshot(key)
        view = _SEER_MAP_VIEWS.get(key, {})
        controller_status = (
            read_controller_status_cache(view.get("controller_status_path"))
            if view.get("controller_status_path") is not None else None
        )
        controller_status = controller_status if isinstance(controller_status, Mapping) else {}
        direct_station = str(controller_status.get("current_station", "") or "-")
        decision_reason = str(controller_status.get("auto_charge_decision_reason", "") or "상태 확인 중")
        dc_details = controller_status.get("dock_charge")
        dc_details = dc_details if isinstance(dc_details, Mapping) else {}
        dc_stage = str(dc_details.get("stage", "IDLE") or "IDLE")
        dc_state = str(dc_details.get("state", "idle") or "idle")
        dc_message = str(dc_details.get("message", "실행 기록 없음") or "실행 기록 없음")
        dc_code = str(dc_details.get("error_code", "") or "")
        cycle_active = bool(controller_status.get("auto_charge_cycle_active", False))
        dock_reason = str(controller_status.get("auto_charge_dock_reason", "") or "상태 확인 중")
        dock_error = str(controller_status.get("auto_charge_dock_error", "") or "")
        dock_pose_text = str(controller_status.get("auto_charge_dock_pose_text", "") or "위치 수신 대기")
        post_push_status = str(controller_status.get("auto_charge_post_push_status", "") or "-")
        dock_latched = bool(controller_status.get("auto_charge_dock_latched", False))
        dock_cmd_state = controller_status.get("auto_charge_dock_signal_state")
        dock_actual_state = controller_status.get("auto_charge_dock_actual_do")
        if dock_actual_state is True:
            dock_state_text = f"DO{dock_do} ON (controller feedback)"
            dock_state_cls = "success"
        elif dock_actual_state is False:
            dock_state_text = f"DO{dock_do} OFF (controller feedback)"
            dock_state_cls = "warning"
        elif dock_cmd_state is True or dock_latched:
            dock_state_text = f"DO{dock_do} ON requested / feedback waiting"
            dock_state_cls = "success"
        elif dock_cmd_state is False:
            dock_state_text = f"DO{dock_do} OFF"
            dock_state_cls = "warning"
        else:
            dock_state_text = f"DO{dock_do} state unknown"
            dock_state_cls = "warning"

        if snapshot is None:
            battery_text = "-"
            charging_text = "확인 불가"
            point_text = "-"
            conn_text = "WAITING"
            conn_cls = "warning"
        else:
            battery = getattr(snapshot, "battery_soc", None)
            battery_text = "-" if battery is None else f"{float(battery):.1f}%"
            charging = getattr(snapshot, "charging", None)
            charging_text = "충전 중" if charging is True else "충전 아님" if charging is False else "확인 불가"
            point_text = str(getattr(snapshot, "last_node_id", "") or "-")
            conn_text = str(getattr(snapshot, "connection_state", "") or "-")
            conn_cls = "success" if conn_text.upper() == "ONLINE" else "warning"

        checked = " checked" if enabled else ""
        restore_checked = " checked" if restore_enabled else ""
        auto_classic_selected = " selected" if auto_charge_mode == "classic" else ""
        auto_dock_selected = " selected" if auto_charge_mode == "dock_charge" else ""
        dc_marker_selected = " selected" if dock_charge_mode == "marker" else ""
        dc_charge_creep_selected = " selected" if dock_charge_mode == "marker_charge_creep" else ""
        dc_classic_selected = " selected" if dock_charge_mode == "classic" else ""
        push_checked = " checked" if post_push_enabled else ""
        push_sql_checked = " checked" if post_push_sql_enabled else ""
        push_path_checked = " checked" if post_push_path_nav_enabled else ""
        log_url = "/seer/auto-charge/log?" + urllib.parse.urlencode({"key": key})
        cards.append(
            f'<section class="panel autocharge-card" data-autocharge-key="{render.esc(key)}">'
            '<div class="panel-head"><div>'
            f'<h2>{render.esc(_seer_nickname_ip_label(spec))}</h2>'
            f'<p class="panel-desc">{render.esc(serial)} · <code>{render.esc(ip)}</code></p>'
            '</div><div class="autocharge-log-actions">'
            f'{render._pill(conn_text, conn_cls)}'
            f'<a class="btn primary" href="{render.esc(log_url + "&format=csv")}">자동충전 로그 다운로드 (CSV)</a>'
            f'<a class="btn" href="{render.esc(log_url)}">원본 JSONL</a>'
            '</div></div>'
            '<div class="panel-body">'
            '<div class="autocharge-live">'
            f'<span><strong>배터리</strong> <span data-ac-battery>{render.esc(battery_text)}</span></span>'
            f'<span><strong>충전</strong> <span data-ac-charging>{render.esc(charging_text)}</span></span>'
            f'<span><strong>자동충전 사이클</strong> <span data-ac-cycle>{"ACTIVE" if cycle_active else "IDLE"}</span></span>'
            f'<span><strong>VDA 현재 포인트</strong> <span data-ac-vda-point>{render.esc(point_text)}</span></span>'
            f'<span><strong>Controller current_station</strong> <span data-ac-controller-station>{render.esc(direct_station)}</span></span>'
            f'<span><strong>도킹 출력</strong> <span data-ac-dock-output>{render.esc(dock_state_text)}</span></span>'
            f'<span><strong>추가 전진 설정</strong> AutoCharge=<span data-ac-post-push-enabled>{"ON" if post_push_enabled else "OFF"}</span> '
            f'· SQL=<span>{"ON" if post_push_sql_enabled else "OFF"}</span> · 일반 Path Nav=<span>{"ON" if post_push_path_nav_enabled else "OFF"}</span></span>'
            f'<span><strong>추가 전진 실행 상태</strong> <span data-ac-post-push>{render.esc(post_push_status)}</span></span>'
            '</div>'
            '<div class="autocharge-dock-diagnostic">'
            '<strong>Adapter 자동 복구:</strong> <span data-ac-adapter-recovery>상태 수신 대기</span><br>'
            f'<strong>자동충전 판단:</strong> <span data-ac-decision-reason>{render.esc(decision_reason)}</span><br>'
            '<strong>자동충전 SOC:</strong> <span data-ac-soc-status>현재 SOC 수신 대기</span><br>'
            '<strong>배터리 단계별 경고:</strong> <span data-ac-soc-warning role="status">현재 SOC 수신 대기</span><br>'
            f'<strong>최근 충전 출력 OFF 요청:</strong> <span data-ac-last-charge-off>{render.esc(str(controller_status.get("auto_charge_last_off_text") or "기록 없음"))}</span><br>'
            '<strong>High SOC 종료 유지:</strong> <span data-ac-high-stop>Adapter 실설정/종료 유지 상태 수신 대기</span><br>'
            '<strong>현재 충전 실상태:</strong> <span data-ac-live-charging>AMR/DO2/충전기 실상태 확인 대기</span><br>'
            '<strong>상시 상태 조회:</strong> <span data-ac-read-only-charging>충전기 응답 대기</span><br>'
            '<strong>최근 START 결과:</strong> <span data-ac-start-result>기록 대기</span><br>'
            '<strong>자동충전 실상태:</strong> <span data-ac-active-charge>대기</span><br>'
            '<strong>충전 감시 기록:</strong> <span data-ac-charge-log>Adapter 상태 수신 대기</span><br>'
            '<strong>로그 기록 상태:</strong> <span data-ac-log-health role="status">충전 로그 확인 중</span><br>'
            '<details open><summary>최근 충전 판단·통신·실상태 (한국시간)</summary>'
            '<div class="autocharge-log-table"><table aria-label="최근 자동충전 로그">'
            '<thead><tr><th>기록 시각 (KST)</th><th>충전 결과</th><th>충전 사유</th><th>AMR 실상태</th><th>충전기 실상태</th></tr></thead>'
            '<tbody data-ac-charge-events><tr><td colspan="5">Adapter 기록 수신 대기</td></tr></tbody></table></div></details>'
            '<strong>충전 위치 판단:</strong> <span data-ac-cp-branch>Adapter의 실제 충전 CP / VDA 판단 수신 대기</span><br>'
            f'<strong>dock_charge 상태:</strong> <span data-ac-dock-charge>{render.esc(dc_state)} / {render.esc(dc_stage)} · {render.esc(dc_message)}{(" [" + render.esc(dc_code) + "]") if dc_code else ""}</span><br>'
            f'<strong>ChargerApp 자동 모드 복귀:</strong> <span data-ac-charger-restore>{render.esc(str(controller_status.get("charger_auto_restore_status", "대기 (상태 수신 전)") or "-"))}</span><br>'
            f'<strong>CP 출발 감지(v17):</strong> <span data-ac-departure>{render.esc(str((controller_status.get("charger_departure_diagnostic") or {}).get("source") or "출발 요청 대기"))} · 목표 {render.esc(str((controller_status.get("charger_departure_diagnostic") or {}).get("target") or "-"))}</span><br>'
            f'<strong>DO{dock_do} 판단:</strong> <span data-ac-dock-reason>{render.esc(dock_reason)}</span>'
            + f'<br><strong>실제 DO5 좌표 비교:</strong> <span data-ac-dock-pose>{render.esc(dock_pose_text)}</span>'
            + f'<br><span data-ac-error-row style="display:{"inline" if dock_error else "none"}"><strong>최근 DO 오류:</strong> <span data-ac-dock-error>{render.esc(dock_error)}</span></span>'
            + '</div>'
            '<section class="autocharge-manual" aria-label="ChargerApp 수동 제어 시험">'
            '<strong>ChargerApp 수동 제어 (SEER 제공 규격 · 등록된 충전기 IP:19106)</strong>'
            '<p class="panel-desc"><strong>충전기 UI 버전:</strong> CHARGER_RBK16_1001_ROBOSHOP_20261020 · '
            '<button type="button" class="btn" data-charger-route-check>WebUI 경로 진단(명령 미전송)</button> '
            '<span data-charger-route-result>아직 진단하지 않음</span></p>'
            f'<p class="panel-desc"><strong>AMR IP:</strong> {render.esc(ip)} · <strong>등록된 충전기 IP:</strong> {render.esc(charger_ip or "미등록")} · Port 19106</p>'
            f'<p class="panel-desc"><strong>19106 연결 진단 (명령 미전송):</strong> '
            f'<button type="button" class="btn" data-charger-control-probe data-charger-key="{render.esc(key)}">19106 TCP 연결 확인</button> '
            '<span data-charger-control-probe-result>조회 전</span></p>'
            f'<p class="panel-desc"><strong>19106 AppCharger/getStatus (읽기 전용):</strong> '
            f'<button type="button" class="btn" data-charger-status-19106-check data-charger-key="{render.esc(key)}">19106 상태 조회</button> '
            '<span data-charger-status-19106-result>조회 전</span></p>'
            '<div class="panel-desc" data-charger-status-19106-fields style="white-space:pre-wrap;font-family:monospace;line-height:1.6">상태 항목: 조회 전</div>'
            '<details class="panel-desc"><summary>19106 상태 응답 원문 · RoboShop Number=0 헤더 비교</summary>'
            '<pre data-charger-status-19106-raw style="white-space:pre-wrap;word-break:break-all;max-height:360px;overflow:auto">조회 후 표시</pre></details>'
            '<p class="panel-desc">이 버튼은 충전기 IP:19106에 RBK16 16바이트 헤더(API 1001)와 AppCharger/setControl JSON을 보냅니다. '
            'SEER 측에서 헤더/번호/필드 의미를 확인해 주었으며 실장비 응답·효과는 별도 검증이 필요합니다. '
            '응답 수신도 실제 충전기 상태 확인이 아닙니다. AMR 이동을 허가하지 않습니다.</p>'
            f'<p class="panel-desc"><strong>최근 요청 결과:</strong> <span data-charger-manual-result>{render.esc(manual_last_text)}</span></p>'
            '<details class="panel-desc"><summary>19106 제어 요청·응답 상세 진단 (패킷 hex / 단계 / 시간)</summary>'
            '<pre data-charger-control-detail style="white-space:pre-wrap;word-break:break-all;max-height:360px;overflow:auto">'
            f'{render.esc(json.dumps(manual_last, ensure_ascii=False, indent=2) if manual_last else "버튼 실행 후 전체 송신 헤더/API 번호·응답 분석을 표시합니다.")}</pre></details>'
            '<form method="post" action="/seer/auto-charge" class="autocharge-manual-form">'
            '<input type="hidden" name="operation" value="charger_manual">'
            f'{render._csrf_field(web._csrf)}'
            f'<input type="hidden" name="key" value="{render.esc(key)}">'
            '<input type="hidden" name="charger_protocol" value="rbk16">'
            '<input type="hidden" name="charger_message_type" value="1001">'
            '<p class="panel-desc"><strong>확인된 통신 규격:</strong> TCP 19106 · 16바이트 RoboKit 헤더 · 제어 API 1001 · JSON 본문.</p>'
            '<label><input type="checkbox" name="safety_confirmed" value="true" required> '
            '현장 안전을 확인했고 제어값의 실제 의미가 미검증인 시험 요청에 동의합니다.</label>'
            '<div class="autocharge-manual-buttons">'
            '<button class="btn" type="submit" name="action" value="manual_mode">수동 모드 요청</button>'
            '<button class="btn" type="submit" name="action" value="automatic_mode">자동 모드 요청</button>'
            '<button class="btn" type="submit" name="action" value="start_charge">충전 시작 요청</button>'
            '<button class="btn" type="submit" name="action" value="stop_charge">충전 중지 요청</button>'
            '</div>'
            '<p class="panel-desc">충전 시작은 start_charging=true, 충전 중지는 stop_charging=true를 명시합니다. '
            '시작/중지는 19106 getStatus에서 충전기 수동 모드를 확인합니다. 제어 후에도 19106으로 재조회합니다. '
            '충전 시작 시 DO2가 OFF면 사용자에게 ON 여부를 물으며, 동의 후 실제 DO2 ON 피드백이 확인돼야 시작합니다. '
            '충전 중 모드 변경은 충전 중지를 먼저 확인하고 수행합니다. 실제 접점 체결은 작업자가 별도 확인해야 합니다.</p>'
            '</form></section>'
            '<form method="post" action="/seer/auto-charge" class="autocharge-form">'
            f'{render._csrf_field(web._csrf)}'
            f'<input type="hidden" name="key" value="{render.esc(key)}">'
            '<label class="autocharge-toggle"><input type="checkbox" name="enabled" value="true"' + checked + '> '
            '<strong>자동충전 사용</strong></label>'
            '<p class="panel-desc" style="margin:6px 0 10px">Auto Charge를 켜면 Low SOC 이하에서 실제 충전을 확인하고, High SOC 이상에서는 실제 충전이 중단될 때까지 확인합니다. 체크 해제 후 저장하면 SOC에 따른 시작과 종료를 적용하지 않습니다. '
            '도킹 과정의 DO2·충전기 시작, 수동 충전 버튼, 모터 복구 후 끊긴 충전의 복원은 유지됩니다. '
            '기존 도킹 충전은 SOC와 무관하게 유지하며, 이동 명령·사용자 중단·안전 조건은 계속 적용합니다.</p>'
            '<label class="autocharge-toggle"><input type="checkbox" name="charger_auto_restore_enabled" value="true"' + restore_checked + '> '
            '<strong>기타 충전 종료도 자동모드 복귀 감시</strong></label>'
            '<p class="panel-desc" style="margin:6px 0 10px">충전 중이던 상태에서 charging=false가 연속 확인되고 DO2 OFF가 확인된 경우에만 1회 전송합니다. '
            '자동충전 사용 중 High SOC 종료는 이 별도 복귀 체크와 무관하게 충전 중단 확인 후 자동모드로 복귀합니다. 체크 시 그 외 충전 종료도 감시합니다. 실제 복귀는 19106 상태로 확인합니다.</p>'
            '<p class="panel-desc" style="margin:6px 0 10px">'
            '자동충전 CP 새 이동/재시도는 현재 SOC가 Low 미만일 때만 전송됩니다. '
            'Low 초과~High 미만에서는 새 CP 명령을 보내지 않으며, 이미 진행 중인 자동충전 CP 이동은 중단하지 않습니다. '
            'SQL amr_move 값과 자동충전 시작 조건은 서로 독립입니다.</p>'
            '<div class="autocharge-grid">'
            f'<label>충전기 IP (AMR {render.esc(ip)})<input name="charger_ip" maxlength="45" '
            f'value="{render.esc(charger_ip_input)}" placeholder="예: 192.168.1.41"></label>'
            '<input type="hidden" name="auto_charge_mode" value="dock_charge">'
            '<p>Low SOC 이하에서는 VDA 위치를 기준으로 충전합니다. 충전 CP에 있으면 DO2 ON을 요청해 실출력을 확인하고 충전기를 수동 모드로 시작합니다. 도킹 직전 위치라면 카메라 도킹을 실행하고, 다른 위치라면 도킹 직전 위치에 도착해 정지한 뒤 카메라 도킹을 실행합니다. 충전 CP에 정지해 있으면 물리·드라이버·소프트 EMC가 함께 켜져 있어도 충전 요청을 보냅니다. High SOC에서는 DO2 OFF와 충전 중단 후 충전기를 자동 모드로 복귀시킵니다.</p>'
            '<label>카메라 도킹 진입 랜드마크<input name="dock_charge_landmark" maxlength="80" required '
            f'value="{render.esc(dock_charge_landmark)}" placeholder="LM1"></label>'
            '<label>자동충전 카메라 도킹 방식<select name="dock_charge_mode">'
            f'<option value="marker_charge_creep"{" selected" if dock_charge_mode not in ("marker_pin_insert", "marker_two_stage", "marker_reapproach", "marker_heading_align") else ""}>3번 · 기존 IMU 직진</option>'
            f'<option value="marker_pin_insert"{" selected" if dock_charge_mode == "marker_pin_insert" else ""}>4번 · 핀 삽입 중 ΔX·각도 보정</option>'
            f'<option value="marker_two_stage"{" selected" if dock_charge_mode == "marker_two_stage" else ""}>5번 · 두 정답 1차→2차 도킹</option>'
            f'<option value="marker_reapproach"{" selected" if dock_charge_mode == "marker_reapproach" else ""}>6번 · ΔZ 접근 → 1회 복귀 → 재도킹</option>'
                f'<option value="marker_heading_align"{" selected" if dock_charge_mode == "marker_heading_align" else ""}>7번 · 맵 시작각 정렬 → 3번 도킹</option>'
            '</select></label>'
            '<p>선택한 3번/4번으로 도킹 · 랜드마크에 있으면 이동 생략 · 4번은 별도 정답을 저장해야 합니다</p>'
            '<p>5번: 1차 핀 진입 전과 2차 완전 삽입 정답을 각각 PREVIEW에서 저장하세요. 1차 성공 후 DO2 ON 실출력과 충전기 수동모드·충전 시작을 확인하고 2차 정답의 ΔX/ΔZ/각도를 보며 전진합니다. 2차 전체 최대속도는 DO2 ON 후 전진 속도입니다. 충전 신호가 먼저 들어와도 2차 정답까지 정렬하며, 2차 정답에서 정지하고 추가 전진은 하지 않습니다. 3·4번의 정지 목표 ΔZ 입력은 5번에 적용되지 않습니다.</p>'
            '<p>랜드마크까지 이동한 경우 기존 이동을 마무리하고 AMR의 실제 정지를 확인한 뒤 카메라 도킹을 시작합니다. DO2 ON 후에는 도킹이 끝날 때까지 일반 자동 OFF와 충전기 자동모드 전환을 보류합니다. DO2가 OFF로 바뀌면 다시 ON하고 최대 3초 동안 실출력을 확인합니다. 충전기 시작 상태가 풀리면 재시작을 요청하고 최대 3초 동안 실상태를 확인합니다. 중지·취소·비상정지·BLOCKED는 그대로 적용됩니다.</p>'
            f'<input type="hidden" name="post_charge_push_distance_mm" value="{post_charge_push_distance_mm:g}">'
            '<label>3·4·7번 · DO2 ON 후 정지 목표 ΔZ (mm)<input type="number" name="post_charge_target_dz_mm" min="-100" max="0" step="0.1" required '
            f'value="{post_charge_target_dz_mm:g}"></label>'
            '<label>3·4·5·7번 · DO2 ON 후 전진 속도 (mm/s) / 5번 2차 최대속도<input type="number" name="post_charge_push_speed_mmps" min="1" max="20" step="0.1" required '
            f'value="{post_charge_push_speed_mmps:g}"></label>'
            '<small class="muted">ΔZ = 현재 PnP Z − 저장한 정답 Z. 전진하면 ΔZ가 감소하며 기본 -19.5mm는 정지 지점입니다(19.5mm 추가 이동 뜻 아님). DO2 ON 후 설정 속도로 전진하며 charging 신호와 관계없이 목표 ΔZ에서 정지합니다. 목표 ΔZ 도달과 AMR 정지를 확인한 뒤 현재 charging=true이면 완료합니다. 새 충전 신호를 다시 요구하지 않습니다. 속도 기본 20mm/s · 저장값은 자동충전과 카메라 화면 초기값에 적용됩니다.</small>'
            '<label>충전 CP<input name="charge_cp" required maxlength="80" '
            f'value="{render.esc(cp)}" placeholder="CP1"></label>'
            '<label>Low SOC (%)<input type="number" name="low_soc" min="0" max="99.9" step="0.1" required '
            f'value="{low:g}"></label>'
            '<label>High SOC (%)<input type="number" name="high_soc" min="0.1" max="100" step="0.1" required '
            f'value="{high:g}"></label>'
            '<label>충전 제어 DO<input type="number" name="charge_do" value="2" readonly></label>'
            '<label>도킹 완료 DO<input type="number" name="docked_signal_do" min="0" max="255" step="1" required '
            f'value="{dock_do}"></label>'
            '<label>감시 주기 (초)<input type="number" name="poll_interval_sec" min="0.2" max="60" step="0.1" required '
            f'value="{poll:g}"></label>'
            '<label>도킹 연속 확인 횟수<input type="number" name="dock_confirm_count" min="1" max="100" step="1" required '
            f'value="{confirms}"></label>'
            '<label>재연결 대기 (초)<input type="number" name="reconnect_delay_sec" min="0.2" max="300" step="0.1" required '
            f'value="{reconnect:g}"></label>'
            '<label>Task 5/6 종료상태 Timeout (초)<input type="number" name="terminal_status_timeout_sec" min="0" max="300" step="0.5" required '
            f'value="{terminal_timeout:g}"></label>'
            '<label>DO5 ON 위치 허용오차 (mm)<input type="number" name="dock_position_tolerance_mm" min="0.1" max="100" step="0.1" required '
            f'value="{dock_pos_mm:g}"></label>'
            '<label>DO5 ON 각도 허용오차 (deg)<input type="number" name="dock_angle_tolerance_deg" min="0.01" max="30" step="0.01" required '
            f'value="{dock_angle_deg:g}"></label>'
            '<label>DO5 OFF 위치 이탈오차 (mm)<input type="number" name="dock_release_position_tolerance_mm" min="0.1" max="500" step="0.1" required '
            f'value="{release_pos_mm:g}"></label>'
            '<label>DO5 OFF 각도 이탈오차 (deg)<input type="number" name="dock_release_angle_tolerance_deg" min="0.01" max="90" step="0.01" required '
            f'value="{release_angle_deg:g}"></label>'
            '<p>아래 CP Path Nav 추가 전진 설정은 카메라 3번의 DO2 ON 후 목표 ΔZ 전진 설정과 별개입니다.</p>'
            '<label class="autocharge-toggle"><span>CP 추가 전진 · 자동충전 이동</span><span><input type="checkbox" name="post_push_enabled" value="true"' + push_checked + '> 적용</span></label>'
            '<label class="autocharge-toggle"><span>CP 추가 전진 · SQL 이동</span><span><input type="checkbox" name="post_push_sql_enabled" value="true"' + push_sql_checked + '> 적용</span></label>'
            '<label class="autocharge-toggle"><span>CP 추가 전진 · 일반 Path Nav</span><span><input type="checkbox" name="post_push_path_nav_enabled" value="true"' + push_path_checked + '> 적용</span></label>'
            '<label>추가 전진 거리 (mm)<input type="number" name="post_push_distance_mm" min="1" max="200" step="1" required '
            f'value="{post_push_distance_mm:g}"></label>'
            '<label>추가 전진 속도 (m/s)<input type="number" name="post_push_speed_mps" min="0.005" max="0.1" step="0.005" required '
            f'value="{post_push_speed_mps:g}"></label>'
            '</div>'
            '<div class="autocharge-actions"><button class="btn primary" type="submit">저장 + 해당 Adapter 적용</button></div>'
            '</form>'
            '</div></section>'
        )

    body_cards = ''.join(cards) if cards else '<p class="error-notice">등록된 SEER AMR이 없습니다.</p>'
    style = (
        '<style id="seer-autocharge-style">'
        '.autocharge-page{display:grid;gap:14px}'
        '.autocharge-card{overflow:visible}'
        '.autocharge-card .panel-head{flex-wrap:wrap}'
        '.autocharge-log-actions{display:flex;gap:8px;align-items:center;flex-wrap:wrap}'
        '.autocharge-log-table{overflow-x:auto;margin:8px 0}'
        '.autocharge-log-table th:first-child,.autocharge-log-table td:first-child{white-space:nowrap;font-variant-numeric:tabular-nums}'
        '.autocharge-live{display:flex;gap:18px;flex-wrap:wrap;margin-bottom:10px;padding:10px 12px;border:1px solid var(--border);border-radius:10px;background:var(--muted-surface)}'
        '.autocharge-dock-diagnostic{margin-bottom:14px;padding:10px 12px;border:1px solid var(--border);border-radius:10px;background:var(--muted-surface);font-size:13px;line-height:1.55}'
        '.autocharge-form{display:grid;gap:14px}'
        '.autocharge-toggle{display:flex;gap:8px;align-items:center}'
        '.autocharge-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(180px,1fr));gap:12px}'
        '.autocharge-grid label{display:grid;gap:6px;font-weight:700}'
        '.autocharge-grid input{width:100%;box-sizing:border-box}'
        '.autocharge-actions{display:flex;justify-content:flex-end}'
        '.autocharge-note{padding:12px 14px;border:1px solid var(--border);border-radius:10px;background:var(--muted-surface)}'
        '.autocharge-manual{padding:12px 14px;border:1px solid var(--border);border-radius:10px;margin-bottom:15px}'
        '.autocharge-manual-form{display:grid;gap:10px}'
        '.autocharge-manual-buttons{display:flex;flex-wrap:wrap;gap:8px}'

        '</style>'
    )
    content = (
        f'{render._flash(q)}{style}<div class="autocharge-page">'
        '<div><h1>자동충전 설정</h1>'
        '<p class="subtitle">AMR IP는 각 로봇 설정의 vehicle_ip를 자동 사용합니다. 여기서는 충전 정책만 AMR별로 수정합니다.</p></div>'
        + body_cards
        + '<div class="autocharge-note"><strong>동작:</strong> Low SOC 이하에서 CP가 아니면 충전 CP로 이동하고, 이미 CP면 Charge DO를 켭니다. '
        'High SOC 이상이면 Charge DO를 끕니다. Docked Signal DO5는 charging=true를 최우선으로 즉시 ON하고, 충전 시작 당시 AMR 실제 도킹 좌표/각도를 저장합니다. 충전 전원만 꺼져 charging=false가 되어도 DO5는 ON을 유지합니다. charging=false일 때 저장된 도킹 좌표에서 이탈 범위(위치 또는 각도)를 2회 연속 초과하면, AMR이 이미 정지했더라도 DO5를 OFF합니다. current_station=CP여도 이탈 판정을 생략하지 않습니다. 좌표가 한 번 흔들리거나 이동 명령만 들어온 경우, 실제 이탈이 연속 확인되지 않으면 DO5를 끄지 않습니다. 재시작 후 충전 좌표가 없는 상태에서는 CP 이름만으로 DO5를 켜지 않으며 실제 CP/추가전진 좌표와 현재 위치가 근접하고 정지한 상태를 3회 확인합니다. SQL/FMS 외부 출발 명령은 별도 의도적인 DO5 해제 경로이며, charging=true일 때는 충전 해제까지 출발을 대기합니다. CP 추가 전진은 자동충전 이동 / SQL 이동 / 일반 Path Nav를 각각 체크해서 적용할 수 있으며, 공통 거리/속도를 사용합니다. 자동충전 이동에서는 CP 도착을 확인한 뒤 지정한 mm/속도로 API 2010 open-loop 직진을 한 번 수행하고, 그 이동이 끝나기 전에는 DO5를 억제합니다. 이 추가 전진은 Path Nav의 라이다/3D카메라 거리 보정을 사용하지 않으며 비상정지는 그대로 유지됩니다. '
        '저장 시 해당 AMR Adapter만 재시작되어 새 값이 적용되며, 값은 runtime/robots.toml에 영구 저장되어 BAT로 WebUI를 다시 시작해도 같은 AMR IP에 자동 복원됩니다.</div>'
        '</div>'
        + '''<script id="seer-autocharge-live-poll">
(function(){
  function setText(card,sel,value){var n=card.querySelector(sel);if(n)n.textContent=(value==null?'':String(value));}
  async function poll(){
    try{
      var r=await fetch('/seer/auto-charge/status?_t='+Date.now(),{cache:'no-store'});
      if(!r.ok)return;
      var p=await r.json(), robots=(p&&p.robots)||{};
      document.querySelectorAll('[data-autocharge-key]').forEach(function(card){
        var key=card.getAttribute('data-autocharge-key'), st=robots[key];if(!st)return;
        setText(card,'[data-ac-battery]',st.battery);
        setText(card,'[data-ac-charging]',st.charging);
        setText(card,'[data-ac-cycle]',st.cycle_active?'ACTIVE':'IDLE');
        setText(card,'[data-ac-vda-point]',st.vda_point);
        setText(card,'[data-ac-controller-station]',st.controller_station);
        setText(card,'[data-ac-dock-output]',st.dock_output);
        setText(card,'[data-ac-post-push-enabled]',st.post_push_enabled?'ON':'OFF');
        setText(card,'[data-ac-post-push]',st.post_push);
        setText(card,'[data-charger-manual-result]',st.charger_manual_result);
        setText(card,'[data-ac-decision-reason]',st.decision_reason);
        var socStatus=st.soc_status||{};
        var socText=socStatus.value==null?'현재 SOC 수신 대기':'SOC '+socStatus.value+'%'+(socStatus.fresh?'':' (이전 값)');
        setText(card,'[data-ac-soc-status]',socText+(socStatus.low==null?'':' · Low '+socStatus.low+'% / High '+socStatus.high+'%')+
          (socStatus.api==null?'':' · API '+socStatus.api)+(socStatus.age_s==null?'':' · '+Number(socStatus.age_s).toFixed(1)+'초 전 수신')+
          (socStatus.query_message?' · '+socStatus.query_message:''));
        var warning=st.soc_warning||{}, warningNode=card.querySelector('[data-ac-soc-warning]');
        setText(card,'[data-ac-soc-warning]',socStatus.fresh?(warning.message||'현재 SOC 수신 대기'):
          (warning.threshold?'마지막 '+warning.message+' · 최신 SOC 미확인':'최신 SOC 미확인'));
        var riskAlerts=Object.values(st.discharge_alerts||{}),riskText=riskAlerts.map(function(a){return a.message||'';}).filter(Boolean).join(' · ');
        if(warningNode&&riskText) warningNode.textContent += ' · '+riskText;
        if(warningNode) warningNode.style.color=riskAlerts.some(function(a){return a.severity==='CRITICAL';})||warning.threshold<=20&&warning.threshold?'#b91c1c':riskAlerts.length||warning.threshold?'#92400e':'';
        var adapterRecovery=st.adapter_recovery||{};
        setText(card,'[data-ac-adapter-recovery]',(adapterRecovery.message||'상태 수신 대기')+
          (adapterRecovery.at?' · '+new Date(adapterRecovery.at*1000).toLocaleTimeString('ko-KR',{timeZone:'Asia/Seoul'}):''));
        setText(card,'[data-ac-last-charge-off]',st.last_charge_off);
        var live=st.live_charging||{},age=Date.now()/1000-Number(live.updated_at||live.checked_at||0),fresh=age>=0&&age<=5;
        var readOnly=st.charge_read_only_status||{}, out=readOnly.do2||{}, amr=readOnly.amr||{}, station=readOnly.charger||{};
        var chargerRead=readOnly.charger_read||{}, lastStart=readOnly.last_start||{}, electrical=station.status||{};
        function liveFlag(sample,value){return sample.fresh?(value===true?'ON':value===false?'OFF':'미확인'):'미확인';}
        var current=station.fresh&&electrical.output_current!=null?Number(electrical.output_current):null;
        var completeFresh=out.fresh&&amr.fresh&&station.fresh&&current!==null&&Number.isFinite(current)&&typeof out.state==='boolean'&&typeof amr.charging==='boolean';
        var confirmed=completeFresh&&out.state===true&&amr.charging===true&&current>0.3;
        var stopped=completeFresh&&amr.charging===false&&Math.abs(current)<=0.3;
        var realState=confirmed?'실제 충전 확인':stopped?'실제 미충전 확인':completeFresh?'충전 피드백 불일치 · 재확인':'일부 최신 실상태 미확인 · 재확인 대기';
        setText(card,'[data-ac-live-charging]',realState+' · AMR 충전 '+liveFlag(amr,amr.charging)+' · DO2 '+liveFlag(out,out.state)+' · 충전기 '+(current===null?'미확인':current+' A')+
          ' · START 재요청 '+(live.restart_count||0)+'회'+(fresh&&live.message?' · 제어 감시: '+live.message:''));
        setText(card,'[data-ac-read-only-charging]','DO2 '+liveFlag(out,out.state)+' · AMR 충전 '+liveFlag(amr,amr.charging)+
          ' · 충전기 '+(station.fresh&&electrical.output_current!=null?electrical.output_current+' A · '+(station.mode||''):'미확인')+
          (chargerRead.ok===false?' · 상태 조회 실패 '+(chargerRead.error||''):''));
        setText(card,'[data-ac-start-result]',(lastStart.message||'기록 대기')+
          (lastStart.start_elapsed_s==null?'':' · START 후 '+lastStart.start_elapsed_s+'초'));
        var activeCharge=readOnly.active_charge||{};
        setText(card,'[data-ac-active-charge]',(activeCharge.message||'대기')+
          (activeCharge.elapsed_s==null?'':' · '+activeCharge.elapsed_s+'초 경과'));
        setText(card,'[data-ac-charge-log]',st.charge_watch_log_error||st.charge_watch_log||'기록 대기');
        var logHealth=st.charge_log_health||{}, gap=st.last_charge_log_gap||{}, logNode=card.querySelector('[data-ac-log-health]');
        setText(card,'[data-ac-log-health]',(logHealth.message||'충전 로그 확인 중')+(gap.message?' · 최근 공백 '+gap.message:''));
        if(logNode) logNode.style.color=(logHealth.state==='GAP'||logHealth.state==='READ_ERROR')?'#b91c1c':'';
        var eventList=card.querySelector('[data-ac-charge-events]');
        var events=st.charge_summary_events||[];
        var eventVersion=events.map(function(evt){return evt.at+'|'+evt.kind;}).join(',');
        if(eventList&&eventList.closest('details').open&&eventList.dataset.eventVersion!==eventVersion){
          var expanded=new Set(Array.from(eventList.querySelectorAll('details[open]'),function(el){return el.dataset.eventKey;}));
          var items=events.slice().reverse().map(function(evt){
            var d=evt.detail||{}, c=evt.context||{}, amr=c.amr_charge||{}, io=c.do2||{}, ch=c.charger||{};
            var pile=ch.status||d.status||d.charger||{}, init=ch.init_status||{}, comm=c.charger_last_read||{}, soc=c.soc||{};
            function flag(value){return value===true?'ON':value===false?'OFF':'미확인';}
            function seen(sample,text){return !sample.observed_at?'미확인':text+(sample.fresh?'':' (이전 값)');}
            var signal=pile.charging_signal;
            if(signal==null)signal=pile.is_charging;
            if(signal==null)signal=pile.charging;
            if(signal==null)signal=pile.charging_status;
            var row=document.createElement('tr');
            var reply=[
              d.action, d.response_stage||d.stage, d.ret_code==null?'':'ret_code='+d.ret_code,
              d.acknowledged==null?'':'ACK='+d.acknowledged,
              d.requested_mode?'요청 '+d.requested_mode+' / START '+flag(d.start_requested)+' / STOP '+flag(d.stop_requested):'',
              d.output_transition==='OUTPUT_STARTED'?'충전기 출력 시작':d.output_transition==='OUTPUT_STOPPED'?'충전기 출력 종료':'',
              d.error||d.reason||d.message||c.decision,
              comm.ok===false?'마지막 getStatus 실패 '+(comm.stage||''):''
            ].filter(Boolean).join(' · ');
            var battery=soc.value==null?evt.soc:soc.value;
            var robot=[
              'SOC '+(battery==null?'미확인':battery+'%'),
              'DO2 '+(io.observed_at?seen(io,flag(io.state)):flag(d.do2==null?d.do_state:d.do2)),
              '충전 '+(amr.observed_at?seen(amr,flag(amr.charging)):flag(d.amr_charging))
            ].join(' · ');
            var pileText=[
              ch.mode?'실모드 '+ch.mode:pile.is_manual===true?'실모드 MANUAL':pile.is_manual===false?'실모드 AUTO':'',
              pile.charging_mode,pile.output_current==null?'':pile.output_current+' A',
              signal==null?'':'신호 '+signal,init.start_charging==null?'':'START 기록 '+flag(init.start_charging)
            ].filter(Boolean).join(' · ');
            [evt.at_kst||'시각 미확인',evt.display_label||'충전 상태',evt.display_reason||reply||'—',robot,
             ch.observed_at?seen(ch,pileText||'미확인'):pileText||'미확인'].forEach(function(value,index){
              var cell=document.createElement('td');cell.textContent=value;row.appendChild(cell);
              if(index===2&&evt.display_reason&&reply&&reply!==value){
                var more=document.createElement('details'), summary=document.createElement('summary');
                more.dataset.eventKey=evt.at+'|'+evt.kind;
                more.open=expanded.has(more.dataset.eventKey);
                summary.textContent='판단·통신 상세';
                more.appendChild(summary);
                var extra=document.createElement('div');extra.textContent=reply;more.appendChild(extra);
                cell.appendChild(more);
              }
            });
            return row;
          });
          if(!items.length){
            var empty=document.createElement('tr'), message=document.createElement('td');
            message.colSpan=5;message.textContent='주요 충전 시작·종료 기록이 아직 없습니다.';empty.appendChild(message);items=[empty];
          }
          eventList.replaceChildren.apply(eventList,items);
          eventList.dataset.eventVersion=eventVersion;
        }
        var hs=st.high_soc_watch||{};
        setText(card,'[data-ac-high-stop]','실제 Auto '+(st.runtime_auto_charge_enabled===true?'ON':st.runtime_auto_charge_enabled===false?'OFF':'미수신')+' / High '+(st.effective_high_soc==null?'미수신':st.effective_high_soc+'%')+' · '+(hs.state||'대기')+' · 충전기 상태 변화 확인 '+(hs.restart_count||0)+'회 · '+(hs.message||''));
        var cp=st.cp_location||{};
        setText(card,'[data-ac-cp-branch]','실제 충전 CP '+(st.effective_charge_cp||'미수신')+' / 판단 VDA '+(cp.vda_point||'미수신')+' · '+(cp.at_charge_cp?'그 자리 직접 충전':cp.approach_blocked?'CP 재확인 대기 · 이동 금지':'위치 확인')+' · '+(cp.source||'대기'));
        setText(card,'[data-ac-charger-restore]',st.charger_restore_status);
        var dep=st.charger_departure||{};
        setText(card,'[data-ac-departure]',dep.version!=='CP_DEPARTURE_V17'?'Adapter v17 상태 미수신 · Adapter 재시작 확인':(dep.source||'출발 요청 대기')+' · 목표 '+(dep.target||'-')+' · 충전기 '+(dep.charger_ip||'IP 미등록')+(dep.requested?(dep.auto_ready?' · AUTO 확인됨':' · AUTO 준비/확인 대기'):''));
        var dc=st.dock_charge||{};
        setText(card,'[data-ac-dock-charge]',(dc.state||'idle')+' / '+(dc.stage||'IDLE')+' · '+(dc.message||'실행 기록 없음')+(dc.error_code?' ['+dc.error_code+']':''));
        setText(card,'[data-ac-dock-reason]',st.dock_reason);
        setText(card,'[data-ac-dock-pose]',st.dock_pose_text);
        setText(card,'[data-ac-dock-error]',st.dock_error);
        var row=card.querySelector('[data-ac-error-row]');if(row)row.style.display=st.dock_error?'inline':'none';
      });
    }catch(_error){}
  }
  poll();window.setInterval(poll,1000);
})();
</script>'''
    )
    return render.page(
        "자동충전",
        content,
        current="/auto-charge",
        brand_title="SEER Auto Charge",
    )


def _seer_file_monitor(serial: str):
    """Build a SEER view whose ONLINE flag means *vehicle* link health.

    The shared :class:`FileMonitor` calls a fresh ``state.json`` "online" even
    when the controller is unreachable, because that property means only that
    the Adapter process is alive.  SEER has an independent MQTT/broker link, so
    an Adapter can keep writing state while reporting ``JIBOT_CONNECTION_LOST``.
    Use that state error to make the operator-facing ONLINE/OFFLINE label match
    the real AMR instead of the local process.
    """

    from core.monitor import FileMonitor  # pyright: ignore[reportMissingImports]

    class SeerFileMonitor(FileMonitor):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            self._seer_vehicle_online = False

        @staticmethod
        def _vehicle_link_lost(snapshot) -> bool:
            for error in getattr(snapshot, "errors", ()) or ():
                if not isinstance(error, dict):
                    continue
                error_type = str(
                    error.get("errorType") or error.get("error_type") or ""
                ).upper()
                if error_type in {
                    "JIBOT_CONNECTION_LOST",
                    "SEER_CONNECTION_LOST",
                    "VEHICLE_LINK_LOST",
                }:
                    return True
            return False

        @property
        def adapter_online(self) -> bool:
            # WebUi historically uses this property for the robot ONLINE pill.
            # Under SEER it must represent the controller link, not state-file
            # freshness. ACS/MQTT reachability has its own acs_broker_connected.
            return bool(self._seer_vehicle_online)

        @property
        def broker_connected(self) -> bool:
            # Back-compat surface read by the unchanged web/server.py after it
            # calls get_snapshot().  Return the same vehicle-link result.
            return bool(self._seer_vehicle_online)

        def get_snapshot(self):
            snapshot = super().get_snapshot()
            adapter_alive = bool(getattr(self, "_fresh", False))
            self._seer_vehicle_online = bool(
                adapter_alive and not self._vehicle_link_lost(snapshot)
            )
            snapshot.connection_state = (
                "ONLINE" if self._seer_vehicle_online else "OFFLINE"
            )
            if snapshot.paused is None:
                snapshot.paused = str(snapshot.working_state or "").upper() == "PAUSED"
            snapshot.blocked = bool(
                str(snapshot.working_state or "").upper() == "BLOCKED"
                or snapshot.field_violation
            )
            return snapshot

    return SeerFileMonitor(serial)


def _toml_string(value: str) -> str:
    escaped = str(value).replace("\\", "\\\\").replace('"', '\\"')
    return f'"{escaped}"'


def _replace_scalar(text: str, section: str, key: str, literal: str) -> str:
    """Replace or add one scalar in a TOML section without reformatting it."""

    lines = text.splitlines(keepends=True)
    active = ""
    section_found = False
    insert_at: Optional[int] = None
    for index, line in enumerate(lines):
        stripped = line.strip()
        if stripped.startswith("[") and stripped.endswith("]"):
            next_section = stripped.strip("[]").strip()
            if active == section and next_section != section and insert_at is not None:
                lines.insert(insert_at, f"{key} = {literal}\n")
                return "".join(lines)
            active = next_section
            if active == section:
                section_found = True
                insert_at = index + 1
            continue
        if active != section or stripped.startswith("#") or "=" not in line:
            continue
        insert_at = index + 1
        left, _separator, _right = line.partition("=")
        if left.strip() != key:
            continue
        newline = "\r\n" if line.endswith("\r\n") else "\n"
        indent = left[: len(left) - len(left.lstrip())]
        lines[index] = f"{indent}{key} = {literal}{newline}"
        return "".join(lines)
    if section_found:
        lines.insert(insert_at if insert_at is not None else len(lines), f"{key} = {literal}\n")
        return "".join(lines)
    raise KeyError(f"missing TOML section [{section}]")


@dataclass(frozen=True)
class DropInPaths:
    """All mutable files used by the drop-in runner.

    The source repository is read-only from this class's perspective.  A copy
    of the original config is created below ``seer_client/runtime`` and local
    IPC is also kept below ``seer_client/runtime``.  The SEER drop-in control
    transport uses localhost TCP, so it does not depend on Unix socket length.
    """

    runtime_dir: Path
    config_path: Path
    robots_path: Path
    log_path: Path
    ipc_root: Path
    # Extensions can remain shared across a fleet, but Recipes are isolated per
    # AMR so selecting/running one robot can never mutate another robot's
    # Block Builder program set. Single-AMR keeps both under runtime_dir.
    hcl_dir: Optional[Path] = None
    recipes_hcl_dir: Optional[Path] = None

    @property
    def extensions_path(self) -> Path:
        from .hcl_config import paths_for

        return paths_for(self.hcl_dir or self.runtime_dir).extensions

    @property
    def recipes_path(self) -> Path:
        from .hcl_config import paths_for

        return paths_for(
            self.recipes_hcl_dir or self.hcl_dir or self.runtime_dir
        ).recipes

    @classmethod
    def defaults(cls) -> "DropInPaths":
        runtime = SEER_CLIENT_ROOT / "runtime"
        return cls(
            runtime_dir=runtime,
            config_path=runtime / "config.toml",
            robots_path=runtime / "robots.toml",
            log_path=runtime / "seer-adapter.log",
            ipc_root=runtime / "ipc",
            hcl_dir=runtime,
            recipes_hcl_dir=runtime,
        )

    @classmethod
    def for_robot(
        cls,
        serial: str,
        *,
        runtime_root: Optional[Path] = None,
        ipc_root: Optional[Path] = None,
    ) -> "DropInPaths":
        """Return isolated config/log paths for one member of a fleet."""

        from core.ipc_paths import safe_serial  # pyright: ignore[reportMissingImports]

        base = Path(runtime_root) if runtime_root is not None else SEER_CLIENT_ROOT / "runtime"
        robot_runtime = base / safe_serial(serial)
        return cls(
            runtime_dir=robot_runtime,
            config_path=robot_runtime / "config.toml",
            robots_path=base / "robots.toml",
            log_path=robot_runtime / "seer-adapter.log",
            ipc_root=(
                Path(ipc_root)
                if ipc_root is not None
                else base / "ipc"
            ),
            # Facility extensions stay fleet-shared; recipes are member-local.
            hcl_dir=base,
            recipes_hcl_dir=robot_runtime,
        )

    def prepare(
        self,
        *,
        serial: str,
        vehicle_ip: str,
        simulator: bool,
        web_host: str,
        web_port: int,
        state_port: int = 19204,
        mqtt_host: Optional[str] = None,
        mqtt_port: Optional[int] = None,
    ) -> None:
        from .hcl_config import ensure_hcl_files

        self.runtime_dir.mkdir(parents=True, exist_ok=True)
        self.ipc_root.mkdir(parents=True, exist_ok=True)
        shared_hcl_dir = self.hcl_dir or self.runtime_dir
        shared_paths = ensure_hcl_files(shared_hcl_dir)
        recipe_dir = self.recipes_hcl_dir or shared_hcl_dir
        if Path(recipe_dir) != Path(shared_hcl_dir):
            # Upgrade path from the old fleet-shared Recipe file: copy the
            # current shared contents once, then each AMR owns its copy.
            from .hcl_config import paths_for

            recipe_target = paths_for(Path(recipe_dir)).recipes
            if not recipe_target.exists():
                recipe_target.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(shared_paths.recipes, recipe_target)
        if not self.config_path.exists():
            shutil.copy2(ADAPTOR_ROOT / "config" / "config.toml", self.config_path)

        text = self.config_path.read_text(encoding="utf-8")
        updates = (
            ("vehicle", "manufacturer", _toml_string("seer")),
            ("vehicle", "serial_number", _toml_string(serial)),
            ("vehicle", "vehicle_ip", _toml_string(vehicle_ip or "127.0.0.1")),
            ("vehicle", "vehicle_port", str(int(state_port))),
            ("factsheet", "series_name", _toml_string("SEER")),
            # The original JIBOT config publishes state every 5 seconds. SEER
            # Live state supports a real 1-second WebUI refresh, so keep the
            # generated drop-in config at the same source cadence.
            ("settings", "state_publish_delay", "1.0"),
            ("web_ui", "enabled", "true"),
            ("web_ui", "host", _toml_string(web_host)),
            ("web_ui", "port", str(int(web_port))),
            # Browser polling is independent from state_publish_delay, but a
            # SEER dashboard should show the new 1 Hz state by default.
            ("web_ui", "page_default_refresh_sec", "1"),
        )
        for section, key, literal in updates:
            text = _replace_scalar(text, section, key, literal)
        if mqtt_host is not None:
            text = _replace_scalar(
                text, "mqtt_broker", "host", _toml_string(mqtt_host)
            )
        if mqtt_port is not None:
            text = _replace_scalar(text, "mqtt_broker", "port", str(int(mqtt_port)))
        self.config_path.write_text(text, encoding="utf-8")

        # ``runtime/robots.toml`` is the persistent operator-state manifest.
        # Older launch code rewrote this file with only id/ip/simulator on every
        # BAT start, discarding WebUI-edited Auto Charge values before they could
        # be restored.  Create a minimal bootstrap manifest only when none exists;
        # run_webui/fleet save the complete validated profile separately.
        if not self.robots_path.exists():
            robot_lines = [
                "# Managed by seer_client/run_webui.py; the original robots.toml is untouched.",
                "[[robot]]",
                f"id = {_toml_string(serial)}",
                f"vehicle_ip = {_toml_string(vehicle_ip or '127.0.0.1')}",
                f"simulator = {str(bool(simulator)).lower()}",
            ]
            self.robots_path.write_text("\n".join(robot_lines) + "\n", encoding="utf-8")


class SeerProcessController:
    """Controller API expected by the original WebUI, backed by ``Popen``."""

    def __init__(
        self,
        command_factory: Callable[[], Sequence[str]],
        *,
        workdir: Path,
        log_path: Path,
        ipc_root: Path,
        control_host: str,
        control_port: int,
        map_cache_path: Optional[Path] = None,
        io_cache_path: Optional[Path] = None,
        active_route_path: Optional[Path] = None,
        stop_timeout: float = 8.0,
    ) -> None:
        self._command_factory = command_factory
        self._workdir = Path(workdir)
        self._log_path = Path(log_path)
        self._ipc_root = Path(ipc_root)
        self._map_cache_path = Path(map_cache_path) if map_cache_path else None
        self._io_cache_path = Path(io_cache_path) if io_cache_path else None
        self._active_route_path = (
            Path(active_route_path) if active_route_path else None
        )
        self._control_host = str(control_host)
        self._control_port = int(control_port)
        self._stop_timeout = float(stop_timeout)
        self._lock = threading.RLock()
        self._process: Optional[subprocess.Popen] = None
        self._log_handle = None
        self._started_at: Optional[float] = None
        self._started_wall_at: Optional[float] = None
        self._last_returncode: Optional[int] = None
        self._launch_count = 0
        self._run_requested = False
        self._restarting = False
        self._offline_since: Optional[float] = None
        self._recovery_retry_at = 0.
        self._recovery_attempts = 0
        self._recovery_status = {"state": "STOPPED", "message": "서비스 시작 대기"}

    def _close_log(self) -> None:
        if self._log_handle is not None:
            self._log_handle.close()
            self._log_handle = None

    def _refresh(self) -> Optional[subprocess.Popen]:
        process = self._process
        if process is not None and process.poll() is not None:
            self._last_returncode = process.returncode
            self._process = None
            self._started_at = None
            self._started_wall_at = None
            self._close_log()
            from .watchdog_bridge import publish_process
            publish_process(self, 'exited')
            if self._active_route_path is not None:
                clear_active_route(self._active_route_path)
                try:
                    self._active_route_path.with_name("seer-block-runtime.json").unlink()
                except FileNotFoundError:
                    pass
            return None
        return process

    def start(self) -> Tuple[bool, str]:
        with self._lock:
            if not self._run_requested:
                self._run_requested = True
                self._offline_since = None
                self._recovery_retry_at = 0.
                self._recovery_attempts = 0
            process = self._refresh()
            if process is not None:
                return True, f"SEER adapter already running (pid={process.pid})"
            command = [str(part) for part in self._command_factory()]
            if self._active_route_path is not None:
                clear_active_route(self._active_route_path)
                block_runtime_path = self._active_route_path.with_name("seer-block-runtime.json")
                try:
                    block_runtime_path.unlink()
                except FileNotFoundError:
                    pass
            else:
                block_runtime_path = None
            self._log_path.parent.mkdir(parents=True, exist_ok=True)
            self._log_handle = self._log_path.open(
                "a", encoding="utf-8", buffering=1
            )
            self._log_handle.write(
                f"\n[{time.strftime('%Y-%m-%d %H:%M:%S')}] launch: "
                + " ".join(command)
                + "\n"
            )
            env = os.environ.copy()
            env["SEER_RUNTIME_ROOT"] = str(self._ipc_root)
            env["SEER_CONTROL_IPC_HOST"] = self._control_host
            env["SEER_CONTROL_IPC_PORT"] = str(self._control_port)
            if self._map_cache_path is not None:
                # Runtime directories are isolated per AMR/IP.  Keep that
                # member's last good cache visible while a fresh CONFIG 4011
                # transfer is in progress; successful downloads replace it
                # atomically.  This avoids a blank map after a transient link
                # failure without ever borrowing another AMR's cache.
                env["SEER_MAP_CACHE_PATH"] = str(self._map_cache_path)
                status_cache_path = self._map_cache_path.with_name("seer-controller-status.json")
                try:
                    status_cache_path.unlink()
                except FileNotFoundError:
                    pass
                env["SEER_STATUS_CACHE_PATH"] = str(status_cache_path)
                jack_status_path = self._map_cache_path.with_name("seer-jack-status.json")
                try:
                    jack_status_path.unlink()
                except FileNotFoundError:
                    pass
                env["SEER_JACK_STATUS_CACHE_PATH"] = str(jack_status_path)
                docking_status_path = self._map_cache_path.with_name("seer-docking-status.json")
                docking_preview_path = self._map_cache_path.with_name("seer-docking-preview.jpg")
                for docking_path in (docking_status_path, docking_preview_path):
                    try:
                        docking_path.unlink()
                    except FileNotFoundError:
                        pass
                env["SEER_DOCKING_STATUS_PATH"] = str(docking_status_path)
                env["SEER_DOCKING_PREVIEW_PATH"] = str(docking_preview_path)
                env["SEER_DOCKING_CONFIG_PATH"] = str(SEER_CLIENT_ROOT / "config" / "docking.json")
            if self._io_cache_path is not None:
                env["SEER_IO_CACHE_PATH"] = str(self._io_cache_path)
            if self._active_route_path is not None:
                env["SEER_ACTIVE_ROUTE_PATH"] = str(self._active_route_path)
            if block_runtime_path is not None:
                env["SEER_BLOCK_RUNTIME_PATH"] = str(block_runtime_path)
            # Importing the unchanged Adapter must not create __pycache__ files
            # in its source tree. All intentional output is below SEER runtime.
            env["PYTHONDONTWRITEBYTECODE"] = "1"
            env.setdefault("PYTHONUTF8", "1")
            launch_wall = time.time()
            from .watchdog_bridge import publish_process
            # Write intent before creating the process. An interrupted launch
            # with no recorded PID is UNKNOWN and must never be duplicated.
            try:
                publish_process(self, 'starting', required=True)
            except RuntimeError as exc:
                self._close_log()
                return False, str(exc)
            try:
                self._process = subprocess.Popen(
                    command,
                    cwd=str(self._workdir),
                    stdout=self._log_handle,
                    stderr=subprocess.STDOUT,
                    text=True,
                    env=env,
                )
            except Exception as exc:
                self._close_log()
                publish_process(self, 'exited')
                return False, f"SEER adapter start failed: {exc}"
            self._started_at = time.monotonic()
            self._started_wall_at = launch_wall
            self._last_returncode = None
            self._launch_count += 1
            from .watchdog_bridge import publish_process
            publish_process(self, 'running')
            return True, f"SEER adapter started (pid={self._process.pid})"

    def stop(self) -> Tuple[bool, str]:
        with self._lock:
            from .watchdog_bridge import publish_process
            if not self._restarting and not getattr(self,'_watchdog_preserve_request',False):
                self._run_requested = False
                self._publish_recovery("STOPPED", "서비스가 정지되어 자동 복구 대기 중입니다")
            process = self._refresh()
            if process is None:
                publish_process(self, 'stopped')
                return True, "SEER adapter already stopped"
            publish_process(self, 'stopping')
            process.terminate()
            try:
                process.wait(timeout=self._stop_timeout)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=2.0)
            actual_returncode = process.returncode
            # Windows TerminateProcess commonly reports a non-zero exit code.
            # This path is an operator-requested Stop, so the dashboard must
            # show inactive/dead rather than failed.
            self._last_returncode = 0
            self._process = None
            self._started_at = None
            self._started_wall_at = None
            self._close_log()
            if self._active_route_path is not None:
                clear_active_route(self._active_route_path)
                try:
                    self._active_route_path.with_name("seer-block-runtime.json").unlink()
                except FileNotFoundError:
                    pass
            publish_process(self, 'stopped')
            return True, f"SEER adapter stopped (exit={actual_returncode})"

    def restart(self) -> Tuple[bool, str]:
        with self._lock:
            self._restarting = True
            try:
                stopped, message = self.stop()
                if not stopped:
                    return False, message
                return self.start()
            finally:
                self._restarting = False

    @property
    def controller_status_path(self):
        return self._map_cache_path.with_name("seer-controller-status.json") if self._map_cache_path is not None else None

    @property
    def recovery_status(self):
        return dict(self._recovery_status)

    def _publish_recovery(self, state, message, *, always=False):
        previous = self._recovery_status
        if not always and (state,message) == (previous.get("state"),previous.get("message")):
            return
        status = dict(state=state,message=message,at=time.time(),attempt=self._recovery_attempts)
        self._recovery_status = status
        path = self._log_path.with_name("adapter-recovery.jsonl")
        try:
            path.parent.mkdir(parents=True,exist_ok=True)
            if path.exists() and path.stat().st_size>=2*1024*1024:
                path.replace(path.with_suffix(".previous.jsonl"))
            with path.open("a",encoding="utf-8") as stream:
                stream.write(json.dumps(status,ensure_ascii=False)+"\n")
        except OSError as exc:
            self._recovery_status = dict(status,log_error=str(exc))

    def recover_offline(self, snapshot, *, busy=False, shutdown=None, telemetry_fresh=True):
        from .adapter_recovery import BOOT_GRACE_S, EXIT_RETRY_BACKOFF_S, OFFLINE_HOLD_S, RETRY_BACKOFF_S
        with self._lock:
            if not self._run_requested or (shutdown is not None and shutdown.is_set()):
                return
            process = self._refresh()
            now = time.monotonic()
            stamp = getattr(snapshot,"state_ts",None)
            online = (telemetry_fresh and process is not None
                and str(getattr(snapshot,"connection_state","")).upper()=="ONLINE"
                and isinstance(stamp,(int,float)) and 0. <= time.time()-stamp <= 15.
                and self._started_wall_at is not None and stamp>=self._started_wall_at)
            if online:
                recovered = bool(self._recovery_attempts or self._offline_since is not None)
                self._offline_since = None
                self._recovery_retry_at = 0.
                if recovered:
                    self._publish_recovery("RECOVERED", "새 AMR 상태로 ONLINE 복귀를 확인했습니다")
                elif self._recovery_status["state"]!="RECOVERED":
                    self._publish_recovery("ONLINE", "Adapter ONLINE 감시 중입니다")
                self._recovery_attempts = 0
                return
            if self._started_at is not None and now-self._started_at < BOOT_GRACE_S:
                if self._recovery_status["state"] != "WAIT_ONLINE":
                    self._publish_recovery("WAIT_ONLINE", "Adapter 시작 후 새 ONLINE 상태를 기다립니다")
                return
            if self._offline_since is None:
                self._offline_since = now
            exited = process is None
            if not exited and now-self._offline_since < OFFLINE_HOLD_S:
                self._publish_recovery("OFFLINE_CHECK", "Adapter OFFLINE 상태가 계속되는지 확인 중입니다")
                return
            if process is not None and busy:
                if now-self._offline_since >= 60.:
                    self._publish_recovery("WAIT_IDLE_CRITICAL", "Adapter OFFLINE 60초 이상 · 이동/도킹/복구 안전 확인 불가 · 강제 재시작 금지 · 긴급 현장 확인 필요")
                else:
                    self._publish_recovery("WAIT_IDLE", "진행 중인 이동·도킹·복구가 있어 Adapter 재시작을 보류합니다")
                return
            if now < self._recovery_retry_at:
                self._publish_recovery("RETRY_WAIT", "ONLINE 미확인 · 재시작 재시도 대기 중입니다")
                return
            self._recovery_attempts += 1
            if exited:
                self._publish_recovery("PROCESS_EXITED",
                    f"Adapter 프로세스 미실행 (마지막 종료 코드 {self._last_returncode}) · Start Service를 실행합니다",
                    always=True)
            else:
                self._publish_recovery("RESTARTING", "OFFLINE 지속 · Stop Service 후 Start Service를 실행합니다", always=True)
            try:
                if shutdown is not None and shutdown.is_set():
                    return
                success,message = self.start() if exited else self.restart()
            except Exception as exc:
                success,message = False,str(exc) or type(exc).__name__
            now = time.monotonic()
            delays = EXIT_RETRY_BACKOFF_S if exited else RETRY_BACKOFF_S
            self._recovery_retry_at = now + delays[min(self._recovery_attempts-1,len(delays)-1)]
            self._publish_recovery("WAIT_ONLINE" if success else "RETRY_WAIT",
                "재시작 완료 · ONLINE 확인 대기" if success else f"재시작 실패 · {message}", always=True)

    def enable(self) -> Tuple[bool, str]:
        return False, "standalone SEER runner has no systemd enable operation"

    def disable(self) -> Tuple[bool, str]:
        return False, "standalone SEER runner has no systemd disable operation"

    def poll(self):
        from core.systemd import ServiceMetrics  # pyright: ignore[reportMissingImports]

        with self._lock:
            process = self._refresh()
            if process is not None:
                uptime = (
                    max(0.0, time.monotonic() - self._started_at)
                    if self._started_at is not None
                    else None
                )
                return ServiceMetrics(
                    exists=True,
                    load_state="loaded",
                    active_state="active",
                    sub_state="running",
                    enabled_state="static",
                    main_pid=process.pid,
                    restarts=max(0, self._launch_count - 1),
                    uptime_sec=uptime,
                )
            failed = self._last_returncode not in (None, 0)
            return ServiceMetrics(
                exists=True,
                load_state="loaded",
                active_state="failed" if failed else "inactive",
                sub_state="failed" if failed else "dead",
                enabled_state="static",
                restarts=max(0, self._launch_count - 1),
            )

    def journal_argv(self, lines: int = 300, follow: bool = True):
        del follow
        return [
            sys.executable,
            str(PRINT_LOG),
            str(self._log_path),
            "--lines",
            str(int(lines)),
        ]

    def manual_command(self, verb: str) -> str:
        return f"python {SEER_CLIENT_ROOT / 'run_webui.py'}  # {verb} from WebUI"


def _seer_selected_robot_persistence_script() -> str:
    """Persist the last selected SEER AMR in this browser.

    Server-rendered robot pages still carry an explicit ``robot`` query/path
    whenever possible.  This small client-side layer handles the two cases the
    server cannot know on a fresh browser request: a generic robot-aware URL
    (for example ``/io``) and reopening the WebUI after the browser was closed.
    Only currently registered SEER adapter keys are accepted from storage.
    """

    valid_keys = sorted(
        {str(key).strip() for key in _SEER_MAP_VIEWS.keys() if str(key).strip()}
    )
    valid_json = json.dumps(valid_keys, ensure_ascii=False, separators=(",", ":"))
    return rf"""
(function(){{
  if(window.__seerSelectedRobotPersistenceInstalled)return;
  window.__seerSelectedRobotPersistenceInstalled=true;
  var STORAGE_KEY='seer.webui.selectedRobot.v1';
  var VALID=new Set({valid_json});
  function clean(value){{return String(value||'').trim();}}
  function isValid(value){{value=clean(value);return !!value&&VALID.has(value);}}
  function readStored(){{
    try{{var value=clean(localStorage.getItem(STORAGE_KEY));if(isValid(value))return value;if(value)localStorage.removeItem(STORAGE_KEY);}}catch(_e){{}}
    return '';
  }}
  function remember(value){{
    value=clean(value);if(!isValid(value))return false;
    try{{localStorage.setItem(STORAGE_KEY,value);}}catch(_e){{}}
    return true;
  }}
  function pathRobot(){{
    var match=String(location.pathname||'').match(/^\/adapter\/([^/]+)/);
    if(!match)return '';
    try{{return decodeURIComponent(match[1]);}}catch(_e){{return match[1];}}
  }}
  function queryRobot(){{
    try{{return clean(new URL(location.href).searchParams.get('robot'));}}catch(_e){{return '';}}
  }}
  function renderedRobot(){{
    var select=document.querySelector('select[name="robot"]');
    if(select&&isValid(select.value))return clean(select.value);
    var current=document.querySelector('[data-seer-amr-label-key][aria-current="page"],.seer-io-robot.is-current');
    if(current){{var value=clean(current.getAttribute('data-seer-amr-label-key'));if(isValid(value))return value;}}
    return '';
  }}
  function robotFromHref(raw){{
    if(!raw)return '';
    try{{
      var url=new URL(raw,location.origin);
      if(url.origin!==location.origin)return '';
      var q=clean(url.searchParams.get('robot'));if(isValid(q))return q;
      var m=url.pathname.match(/^\/adapter\/([^/]+)/);
      if(m){{var v='';try{{v=decodeURIComponent(m[1]);}}catch(_e){{v=m[1];}}if(isValid(v))return v;}}
    }}catch(_e){{}}
    return '';
  }}
  function adapterPathKey(key){{
    return encodeURIComponent(key).replace(/%3A/gi,':');
  }}
  function scopedHref(path,key,oldUrl){{
    var encoded=adapterPathKey(key);
    if(path==='/actions')return '/adapter/'+encoded+'/actions';
    var url=oldUrl?new URL(oldUrl,location.origin):new URL(path,location.origin);
    url.pathname=path;url.searchParams.set('robot',key);
    return url.pathname+url.search+url.hash;
  }}
  function rewriteRobotAwareLinks(key){{
    if(!isValid(key))return;
    document.querySelectorAll('a[href]').forEach(function(anchor){{
      var raw=anchor.getAttribute('href');if(!raw)return;
      try{{
        var url=new URL(raw,location.origin);if(url.origin!==location.origin)return;
        if(url.pathname==='/actions')anchor.setAttribute('href',scopedHref('/actions',key,raw));
        else if(['/camera','/recipe-builder','/io','/vda5050','/fleet-map'].indexOf(url.pathname)>=0)anchor.setAttribute('href',scopedHref(url.pathname,key,raw));
      }}catch(_e){{}}
    }});
  }}
  var explicit=queryRobot()||pathRobot();
  var selected='';
  if(isValid(explicit)){{remember(explicit);selected=explicit;}}
  else selected=readStored();
  if(!selected){{var rendered=renderedRobot();if(isValid(rendered)){{remember(rendered);selected=rendered;}}}}
  if(selected)rewriteRobotAwareLinks(selected);

  var genericRoutes=['/camera','/recipe-builder','/io','/vda5050','/fleet-map'];
  if(selected&&!isValid(explicit)){{
    var pathname=String(location.pathname||'');
    if(pathname==='/actions'){{location.replace('/adapter/'+adapterPathKey(selected)+'/actions');return;}}
    if(genericRoutes.indexOf(pathname)>=0){{
      try{{var target=new URL(location.href);target.searchParams.set('robot',selected);location.replace(target.pathname+target.search+target.hash);return;}}catch(_e){{}}
    }}
  }}

  document.addEventListener('click',function(event){{
    var anchor=event.target&&event.target.closest?event.target.closest('a[href]'):null;if(!anchor)return;
    var robot=robotFromHref(anchor.getAttribute('href'));if(robot)remember(robot);
  }},true);
  document.addEventListener('submit',function(event){{
    var form=event.target;if(!form||!form.querySelector)return;
    var input=form.querySelector('[name="robot"]');if(input&&isValid(input.value))remember(input.value);
  }},true);
  document.addEventListener('change',function(event){{
    var input=event.target;if(input&&input.matches&&input.matches('select[name="robot"]')&&isValid(input.value))remember(input.value);
  }},true);
}})();
"""


def _decorate_seer_selected_robot_nav(render, output: str, spec) -> str:
    """Keep robot-aware global destinations scoped to the selected SEER AMR.

    The upstream WebUI navigation is intentionally global (``/actions``,
    ``/camera`` ...).  In a multi-SEER deployment those URLs do not carry the
    adapter key, so the destination page has no context and falls back to the
    first configured robot.  Rewrite only robot-aware links after a SEER robot
    has been selected.  Unknown/non-SEER pages keep the upstream behavior.
    """

    if getattr(spec, "manufacturer", "") != "seer":
        return output

    raw_key = str(getattr(spec, "key", "") or "").strip()
    if not raw_key:
        return output
    path_key = render.esc(urllib.parse.quote(raw_key, safe=":"))
    query_key = render.esc(urllib.parse.quote(raw_key, safe=":"))
    replacements = (
        ('href="/actions"', f'href="/adapter/{path_key}/actions"'),
        ('href="/camera"', f'href="/camera?robot={query_key}"'),
        ('href="/recipe-builder"', f'href="/recipe-builder?robot={query_key}"'),
        ('href="/io"', f'href="/io?robot={query_key}"'),
        ('href="/vda5050"', f'href="/vda5050?robot={query_key}"'),
        ('href="/fleet-map"', f'href="/fleet-map?robot={query_key}"'),
    )
    for before, after in replacements:
        output = output.replace(before, after)
    return output


def _decorate_seer_adapter_navigation(render, output: str, spec, *, current: str) -> str:
    """Arrange the SEER detail navigation and title as two clean rows.

    The original detail renderer also puts lowercase actions/tests/logs in the
    ``head-actions`` area.  ``Actions`` already exists in the global navigation,
    so keeping that second copy wastes enough width to wrap the controls onto a
    new row.  SEER keeps the global Actions entry and exposes only the two
    robot-scoped destinations beside Factsheet.
    """

    if getattr(spec, "manufacturer", "") != "seer":
        return output

    output = _decorate_seer_selected_robot_nav(render, output, spec)
    key = render.esc(getattr(spec, "key", ""))
    # Remove only the duplicate detail-header links. The global /actions entry
    # is intentionally retained.
    for leaf in ("actions", "tests", "logs"):
        output = output.replace(
            f'<a class="btn ghost" href="/adapter/{key}/{leaf}">{leaf}</a>',
            "",
            1,
        )

    # Keep the robot title and Refresh control together, but place that group
    # on its own full-width row below the global navigation.  The class is
    # SEER-specific so the original Adapter renderer and other manufacturers
    # remain untouched.
    output = output.replace(
        '<div class="head-actions">',
        '<div class="head-actions seer-detail-heading">',
        1,
    )

    nav_end = output.find("</nav>")
    if nav_end < 0:
        return output
    tests_href = f'/adapter/{key}/tests'
    logs_href = f'/adapter/{key}/logs'
    # The decorator is shared by dashboard/actions/tests/logs renderers. Avoid
    # adding the context links twice if another wrapper has already handled it.
    navigation = output[:nav_end]
    if tests_href in navigation or logs_href in navigation:
        return output
    tests_current = ' aria-current="page"' if current == "tests" else ""
    logs_current = ' aria-current="page"' if current == "logs" else ""
    links = (
        f'<a class="nav-link seer-context-link" href="{tests_href}"'
        f'{tests_current}>Tests</a>'
        f'<a class="nav-link seer-context-link" href="{logs_href}"'
        f'{logs_current}>Logs</a>'
    )
    return output[:nav_end] + links + output[nav_end:]


def _bind_seer_hcl_sources(web, paths: DropInPaths) -> None:
    """Point the unchanged source editor at SEER-local persistent HCL files."""

    def hcl_paths(self):
        return {
            "extensions.hcl": paths.extensions_path,
            "recipes.hcl": paths.recipes_path,
            "robots.hcl": self._robots_path,
        }

    web._hcl_paths = MethodType(hcl_paths, web)
    web._seer_recipes_path = paths.recipes_path


def _bind_seer_recipe_builder(
    web,
    *,
    validate_recipe: Callable[[Path], Tuple[bool, str]],
    apply_recipe: Callable[[], Tuple[bool, str]],
) -> None:
    """Attach SEER-only block Recipe validation/apply callbacks to WebUi."""

    web._seer_validate_recipe = validate_recipe
    web._seer_apply_recipe = apply_recipe


def _preserve_live_soc_for_restart(web, key: str, member) -> Optional[float]:
    """Capture the current live SOC so an Adapter restart does not flash 100%."""

    try:
        snap = web._monitor_snapshot(key)
        value = getattr(snap, "battery_soc", None) if snap is not None else None
        numeric = float(value)
    except (AttributeError, TypeError, ValueError):
        return None
    if not math.isfinite(numeric) or not 0.0 <= numeric <= 100.0:
        return None
    member.restart_battery_soc = round(numeric, 2)
    return member.restart_battery_soc


_BROWSER_PING_PATH = "/__seer_browser_ping"
_BROWSER_HEARTBEAT_SCRIPT = r"""<script>
(function(){
  const ping = () => fetch('/__seer_browser_ping', {
    method: 'GET',
    cache: 'no-store',
    credentials: 'same-origin'
  }).catch(() => {});
  ping();
  window.setInterval(ping, 1000);
})();
</script>"""


def _enable_browser_presence(web) -> None:
    """Track an already-open WebUI tab without touching the base WebUI files.

    Every rendered HTML page gets a tiny same-origin heartbeat.  When this
    Python process is restarted while the browser tab remains open, that old tab
    starts pinging the newly started HTTP server again.  The launcher can then
    reuse it instead of creating a duplicate tab.
    """

    if bool(getattr(web, "_seer_browser_presence_enabled", False)):
        return
    seen = threading.Event()
    web._seer_browser_seen = seen
    web._seer_browser_seen_at = 0.0

    original_dispatch_get = web._dispatch_get

    def dispatch_get(self, handler):
        path = urllib.parse.urlsplit(handler.path).path
        if path == _BROWSER_PING_PATH:
            self._seer_browser_seen_at = time.monotonic()
            self._seer_browser_seen.set()
            handler._json(200, {"ok": True})
            return
        return original_dispatch_get(handler)

    web._dispatch_get = MethodType(dispatch_get, web)

    handler_cls = web._server.RequestHandlerClass
    original_html = handler_cls._html

    def html_with_browser_ping(self, code: int, body: str):
        if code == 200 and _BROWSER_PING_PATH not in body:
            lower = body.lower()
            marker = lower.rfind("</body>")
            if marker >= 0:
                from .docking_monitor_ui import docking_monitor_html
                assets = docking_monitor_html(_SEER_MAP_VIEWS.keys())
                body = body[:marker] + assets + _BROWSER_HEARTBEAT_SCRIPT + body[marker:]
        return original_html(self, code, body)

    handler_cls._html = html_with_browser_ping
    web._seer_browser_presence_enabled = True


def _browser_url(host: str, port: int) -> str:
    host = str(host or "127.0.0.1").strip()
    if host in {"0.0.0.0", "::", "[::]"}:
        host = "127.0.0.1"
    if ":" in host and not host.startswith("["):
        host = f"[{host}]"
    return f"http://{host}:{int(port)}/"


def _open_or_reuse_browser(web, host: str, *, wait_for_existing_sec: float = 1.35) -> bool:
    """Open WebUI once, but keep using an already-open WebUI tab when present."""

    url = _browser_url(host, web.port)
    seen = getattr(web, "_seer_browser_seen", None)
    if seen is not None and seen.wait(max(0.0, float(wait_for_existing_sec))):
        print(f"[SEER WEBUI BROWSER] 기존 WebUI 탭을 계속 사용합니다: {url}")
        return True
    try:
        # new=0 asks the platform browser controller to reuse the current browser
        # window when possible instead of forcing a new browser window.
        opened = bool(webbrowser.open(url, new=0, autoraise=True))
    except Exception as exc:  # browser launch failure must never stop WebUI
        print(f"[SEER WEBUI BROWSER] 자동 열기 실패: {type(exc).__name__}: {exc}")
        return False
    if opened:
        print(f"[SEER WEBUI BROWSER] WebUI를 기본 브라우저에서 열었습니다: {url}")
    else:
        print(f"[SEER WEBUI BROWSER] 자동 열기를 요청했지만 브라우저가 응답하지 않았습니다: {url}")
    return opened


def _suppress_client_disconnect_tracebacks(web) -> None:
    """Silence expected browser disconnects without hiding server failures.

    Chrome/Edge can cancel an in-flight auto-refresh GET when a newer refresh,
    navigation, or tab close wins.  Windows reports that normal client-side
    cancellation as WinError 10053/10054 while ``wfile.write`` is sending the
    HTML body.  ``socketserver`` otherwise prints a full traceback even though
    the WebUI and Adapter remain healthy.
    """

    server = getattr(web, "_server", None)
    if server is None or bool(getattr(server, "_seer_disconnect_filter", False)):
        return
    original_handle_error = server.handle_error

    def handle_error(self, request, client_address):
        del self
        error = sys.exception()
        if isinstance(
            error,
            (ConnectionAbortedError, ConnectionResetError, BrokenPipeError),
        ):
            return
        return original_handle_error(request, client_address)

    server.handle_error = MethodType(handle_error, server)
    server._seer_disconnect_filter = True


def _require_motion_confirmation(specs: Sequence[object]) -> None:
    """Apply the WebUI confirmation gate to every configured motion Recipe."""

    from web import server  # pyright: ignore[reportMissingImports]

    required = list(server._CONFIRM_REQUIRED_ACTIONS)
    for spec in specs:
        for recipe in getattr(spec, "recipes", ()):
            action_type = str(getattr(recipe, "action_type", ""))
            if bool(getattr(recipe, "motion", False)) and action_type not in required:
                required.append(action_type)
    server._CONFIRM_REQUIRED_ACTIONS = tuple(required)


class SeerWebUiApplication:
    """Build and serve the original WebUI for one SEER real/simulated AMR."""

    def __init__(
        self,
        *,
        serial: str,
        simulator: bool,
        vehicle_ip: str,
        username: str,
        password: str,
        host: str = "127.0.0.1",
        port: int = 9010,
        mqtt_host: Optional[str] = None,
        mqtt_port: Optional[int] = None,
        x: float = 0.0,
        y: float = 0.0,
        theta: float = 0.0,
        battery: float = 70.0,
        charging: bool = False,
        state_port: int = 19204,
        control_port: int = 19205,
        task_port: int = 19206,
        config_port: int = 19207,
        other_port: int = 19210,
        motor_names: str = "",
        auto_start: bool = True,
        auto_charge_enabled: bool = False,
        charger_auto_restore_enabled: bool = False,
        charger_ip: str = "",
        auto_charge_mode: str = "classic",
        dock_charge_landmark: str = "LM1",
        dock_charge_mode: str = "marker",
        post_charge_push_distance_mm: float = 2.0,
        post_charge_target_dz_mm: float = -19.5,
        post_charge_push_speed_mps: float = 0.02,
        charge_cp: str = "CP1",
        low_soc: float = 70.0,
        high_soc: float = 80.0,
        charge_do: int = 2,
        docked_signal_do: int = 5,
        poll_interval_sec: float = 0.5,
        dock_confirm_count: int = 3,
        reconnect_delay_sec: float = 3.0,
        terminal_status_timeout_sec: float = 3.0,
        dock_position_tolerance_mm: float = 3.0,
        dock_angle_tolerance_deg: float = 0.3,
        dock_release_position_tolerance_mm: float = 15.0,
        dock_release_angle_tolerance_deg: float = 1.0,
        post_push_enabled: bool = False,
        post_push_sql_enabled: bool = False,
        post_push_path_nav_enabled: bool = False,
        post_push_distance_mm: float = 20.0,
        post_push_speed_mps: float = 0.02,
        webui_vda_transport: str = "mqtt",
        paths: Optional[DropInPaths] = None,
        control_ipc_port: Optional[int] = None,
        launch_config_path: Optional[Path] = None,
    ) -> None:
        if not serial.strip():
            raise ValueError("serial is required")
        if not simulator and not vehicle_ip.strip():
            raise ValueError("--vehicle-ip is required without --simulator")
        if not username.strip():
            raise ValueError("WebUI username is required")
        if len(password) < 12:
            raise ValueError("WebUI password must be at least 12 characters")
        if any(
            token in password.lower()
            for token in ("set-me", "changeme", "password", "admin")
        ):
            raise ValueError("WebUI password contains a forbidden placeholder token")

        self.serial = serial.strip()
        self.simulator = bool(simulator)
        self.vehicle_ip = vehicle_ip.strip()
        self.username = username.strip()
        self.password = password
        self.host = host
        self.requested_port = int(port)
        self.mqtt_host = mqtt_host
        self.mqtt_port = mqtt_port
        self.launch_config_path = Path(launch_config_path).resolve() if launch_config_path is not None else DEFAULT_LAUNCH_CONFIG_PATH.resolve()
        self.x, self.y, self.theta = float(x), float(y), float(theta)
        self.battery = max(0.0, min(100.0, float(battery)))
        self.charging = bool(charging)
        # Set only from a live monitor snapshot immediately before an Adapter
        # restart. Real-mode startup should not guess from the static fleet value.
        self.restart_battery_soc: Optional[float] = None
        self.state_port = int(state_port)
        self.control_port = int(control_port)
        self.task_port = int(task_port)
        self.config_port = int(config_port)
        self.other_port = int(other_port)
        self.motor_names = motor_names
        self.auto_start = bool(auto_start)
        self.auto_charge_enabled = bool(auto_charge_enabled)
        self.charger_auto_restore_enabled = bool(charger_auto_restore_enabled)
        self.charger_ip = str(charger_ip or "").strip()
        self.auto_charge_mode = str(auto_charge_mode or "classic")
        self.dock_charge_landmark = str(dock_charge_landmark or "LM1")
        self.dock_charge_mode = str(dock_charge_mode or "marker")
        self.post_charge_push_distance_mm = float(post_charge_push_distance_mm)
        self.post_charge_target_dz_mm = _post_charge_target_dz_from_form({"post_charge_target_dz_mm": post_charge_target_dz_mm})
        self.post_charge_push_speed_mps = _post_charge_push_speed_from_form({"post_charge_push_speed_mps": post_charge_push_speed_mps})
        self.charge_cp = str(charge_cp or "CP1").strip()
        self.low_soc = float(low_soc)
        self.high_soc = float(high_soc)
        self.charge_do = int(charge_do)
        self.docked_signal_do = int(docked_signal_do)
        self.poll_interval_sec = float(poll_interval_sec)
        self.dock_confirm_count = int(dock_confirm_count)
        self.reconnect_delay_sec = float(reconnect_delay_sec)
        self.terminal_status_timeout_sec = float(terminal_status_timeout_sec)
        self.dock_position_tolerance_mm = float(dock_position_tolerance_mm)
        self.dock_angle_tolerance_deg = float(dock_angle_tolerance_deg)
        self.dock_release_position_tolerance_mm = float(dock_release_position_tolerance_mm)
        self.dock_release_angle_tolerance_deg = float(dock_release_angle_tolerance_deg)
        self.post_push_enabled = bool(post_push_enabled)
        self.post_push_sql_enabled = bool(post_push_sql_enabled)
        self.post_push_path_nav_enabled = bool(post_push_path_nav_enabled)
        self.post_push_distance_mm = float(post_push_distance_mm)
        self.post_push_speed_mps = float(post_push_speed_mps)
        self.webui_vda_transport = str(webui_vda_transport or "mqtt").strip().lower()
        if self.webui_vda_transport not in {"local", "mqtt"}:
            raise ValueError("webui_vda_transport must be 'local' or 'mqtt'")
        self.paths = paths or DropInPaths.defaults()
        self.sql_dock_snapshot_path = self.paths.runtime_dir / "seer-sql-dock-live.json"
        from .dropin_control import reserve_local_port

        self.control_host = "127.0.0.1"
        # Keep the SEER vehicle CONTROL port separate from the localhost-only
        # WebUI -> Adapter command channel. Fleet callers can pre-allocate a
        # distinct port for every member; single-AMR keeps the proven original
        # behavior and asks the OS for one free port here.
        self.control_ipc_port = (
            int(control_ipc_port)
            if control_ipc_port is not None
            else reserve_local_port()
        )
        self.paths.prepare(
            serial=self.serial,
            vehicle_ip=self.vehicle_ip,
            simulator=self.simulator,
            web_host=self.host,
            web_port=self.requested_port,
            state_port=self.state_port,
            mqtt_host=self.mqtt_host,
            mqtt_port=self.mqtt_port,
        )
        self.controller = SeerProcessController(
            self.adapter_command,
            workdir=self.paths.runtime_dir,
            log_path=self.paths.log_path,
            ipc_root=self.paths.ipc_root,
            map_cache_path=self.paths.runtime_dir / "seer-map.json",
            io_cache_path=self.paths.runtime_dir / "seer-io.json",
            active_route_path=self.paths.runtime_dir / "seer-active-route.json",
            control_host=self.control_host,
            control_port=self.control_ipc_port,
        )
        from core.ipc_paths import safe_serial
        self.controller._watchdog_vda_path = self.paths.ipc_root / safe_serial(self.serial) / 'state.json'
        self.web = None
        self.vda_traces = {}

    def adapter_command(self) -> Sequence[str]:
        command = [
            sys.executable,
            str(RUN_ADAPTER),
            "--config",
            str(self.paths.config_path),
            "--seer-extensions-path",
            str(self.paths.extensions_path),
            "--seer-recipes-path",
            str(self.paths.recipes_path),
            "--id",
            self.serial,
        ]
        if self.simulator:
            command.extend(
                (
                    "--simulator",
                    "--x",
                    str(self.x),
                    "--y",
                    str(self.y),
                    "--theta",
                    str(self.theta),
                    "--battery",
                    str(self.battery),
                )
            )
            if self.charging:
                command.append("--charging")
        else:
            command.extend(("--vehicle-ip", self.vehicle_ip))
        if self.mqtt_host:
            command.extend(("--mqtt-host", self.mqtt_host))
        if self.mqtt_port:
            command.extend(("--mqtt-port", str(self.mqtt_port)))
        command.extend(
            (
                "--seer-state-port",
                str(self.state_port),
                "--seer-control-port",
                str(self.control_port),
                "--seer-task-port",
                str(self.task_port),
                "--seer-config-port",
                str(self.config_port),
                "--seer-other-port",
                str(self.other_port),
            )
        )
        if self.motor_names:
            command.extend(("--seer-motor-names", self.motor_names))
        if self.restart_battery_soc is not None:
            command.extend(("--seer-startup-battery-soc", str(self.restart_battery_soc)))
        command.extend(
            (
                "--seer-charger-auto-restore-enabled",
                "true" if self.charger_auto_restore_enabled else "false",
                "--seer-charger-ip",
                self.charger_ip,
                "--seer-sql-dock-snapshot-path",
                str(self.sql_dock_snapshot_path),
                "--seer-auto-charge-enabled",
                "true" if self.auto_charge_enabled else "false",
                "--seer-auto-charge-mode",
                self.auto_charge_mode,
                "--seer-dock-charge-landmark",
                self.dock_charge_landmark,
                "--seer-dock-charge-dock-mode",
                self.dock_charge_mode,
                "--seer-post-charge-push-distance-mm",
                str(self.post_charge_push_distance_mm),
                "--seer-post-charge-target-dz-mm",
                str(self.post_charge_target_dz_mm),
                "--seer-post-charge-push-speed-mps",
                str(self.post_charge_push_speed_mps),
                "--seer-auto-charge-cp",
                self.charge_cp,
                "--seer-auto-charge-low-soc",
                str(self.low_soc),
                "--seer-auto-charge-high-soc",
                str(self.high_soc),
                "--seer-auto-charge-do",
                str(self.charge_do),
                "--seer-auto-charge-docked-signal-do",
                str(self.docked_signal_do),
                "--seer-auto-charge-poll-interval",
                str(self.poll_interval_sec),
                "--seer-auto-charge-dock-confirm-count",
                str(self.dock_confirm_count),
                "--seer-auto-charge-reconnect-delay",
                str(self.reconnect_delay_sec),
                "--seer-auto-charge-terminal-status-timeout",
                str(self.terminal_status_timeout_sec),
                "--seer-auto-charge-dock-position-tolerance-mm",
                str(self.dock_position_tolerance_mm),
                "--seer-auto-charge-dock-angle-tolerance-deg",
                str(self.dock_angle_tolerance_deg),
                "--seer-auto-charge-dock-release-position-tolerance-mm",
                str(self.dock_release_position_tolerance_mm),
                "--seer-auto-charge-dock-release-angle-tolerance-deg",
                str(self.dock_release_angle_tolerance_deg),
                "--seer-auto-charge-post-push-enabled",
                "true" if self.post_push_enabled else "false",
                "--seer-auto-charge-post-push-distance-mm",
                str(self.post_push_distance_mm),
                "--seer-auto-charge-post-push-speed-mps",
                str(self.post_push_speed_mps),
            )
        )
        return command

    def _spec(
        self,
        config,
        *,
        key: str = "seer",
        display_name: str = "SEER Adapter",
    ):
        from config.recipes import recipe_variables  # pyright: ignore[reportMissingImports]
        from core.action_registry import ActionParameterSpec  # pyright: ignore[reportMissingImports]
        from core.registry import (  # pyright: ignore[reportMissingImports]
            ActionModuleView,
            AdaptorSpec,
            Diagnostic,
            InstantAction,
            RecipeView,
        )

        configured_enabled = {
            str(getattr(action, "action_type", "")): bool(
                getattr(action, "enabled", True)
            )
            for action in getattr(config, "actions", ())
        }
        path_nav = InstantAction(
            "seerPathNav",
            "SEER Path Navigation",
            motion=True,
            parameters=(
                ActionParameterSpec("id", required=True, placeholder="LM1"),
                ActionParameterSpec(
                    "navigation_mode",
                    required=True,
                    choices=("path", "free", "reentry"),
                ),
                ActionParameterSpec("source_id", placeholder="SELF_POSITION"),
                ActionParameterSpec("task_id", placeholder="optional task id"),
                ActionParameterSpec(
                    "route_points",
                    placeholder='["LM1", "LM5", "LM4"]',
                    value_type="json",
                ),
                ActionParameterSpec("free_nav_x", input_type="number"),
                ActionParameterSpec("free_nav_y", input_type="number"),
                ActionParameterSpec("free_nav_theta", input_type="number"),
                ActionParameterSpec("reentry_id", placeholder="LM1"),
                ActionParameterSpec("reentry_x", input_type="number"),
                ActionParameterSpec("reentry_y", input_type="number"),
                ActionParameterSpec("reentry_theta", input_type="number"),
                ActionParameterSpec(
                    "waypoint_delay_sec",
                    input_type="number",
                    placeholder="0",
                ),
            ),
        )
        coordinate_nav = InstantAction(
            "seerCoordinateNav",
            "SEER Coordinate Navigation",
            motion=True,
            parameters=(
                ActionParameterSpec("x", required=True, input_type="number", placeholder="0.0 m"),
                ActionParameterSpec("y", required=True, input_type="number", placeholder="0.0 m"),
                ActionParameterSpec("theta_deg", required=True, input_type="number", placeholder="0 deg"),
            ),
        )
        translate = InstantAction(
            "seerTranslate",
            "SEER Straight Translation",
            motion=True,
            parameters=(
                ActionParameterSpec("distance_m", required=True, input_type="number", placeholder="0.1"),
                ActionParameterSpec("linear_speed_mps", required=True, input_type="number", placeholder="0.05"),
                ActionParameterSpec("lateral", choices=("forward", "lateral")),
            ),
        )
        turn = InstantAction(
            "seerTurn",
            "SEER Turn",
            motion=True,
            parameters=(
                ActionParameterSpec("angle_deg", required=True, input_type="number", placeholder="90"),
                ActionParameterSpec("angular_speed_deg_s", required=True, input_type="number", placeholder="5"),
            ),
        )
        set_do = InstantAction(
            "seerSetDO",
            "SEER Digital Output",
            motion=False,
            parameters=(
                ActionParameterSpec("id", required=True, input_type="number"),
                ActionParameterSpec(
                    "status", required=True, choices=("on", "off")
                ),
            ),
        )
        jack_load = InstantAction(
            "seerJackLoad",
            "SEER - Jack 올리기",
            motion=True,
        )
        jack_unload = InstantAction(
            "seerJackUnload",
            "SEER - Jack 내리기",
            motion=True,
        )
        wait_action = InstantAction(
            "seerWait",
            "SEER Recipe Wait",
            motion=False,
            parameters=(
                ActionParameterSpec("seconds", input_type="number", placeholder="1"),
            ),
        )
        camera_dock_preview = InstantAction(
            "seerCameraDockPreview",
            "SEER Camera Docking Preview",
            motion=False,
            parameters=(
                ActionParameterSpec("max_runtime_s", input_type="number", placeholder="300"),
                ActionParameterSpec("marker_target_mode", input_type="text", placeholder="marker / marker_charge_creep / marker_pin_insert / marker_two_stage"),
            ),
        )
        camera_dock = InstantAction(
            "seerCameraDock",
            "SEER Camera Docking Start",
            motion=True,
            parameters=(
                ActionParameterSpec("max_runtime_s", input_type="number", placeholder="300"),
                ActionParameterSpec("dock_mode", input_type="text", placeholder="classic / marker / marker_charge_creep / marker_pin_insert / marker_two_stage"),
                ActionParameterSpec("charging_timeout_s", input_type="number", placeholder="100"),
                ActionParameterSpec("post_charge_push_distance_mm", input_type="number", placeholder="2 (legacy)"),
                ActionParameterSpec("post_charge_target_dz_mm", input_type="number", placeholder="-19.5 mm"),
                ActionParameterSpec("post_charge_push_speed_mps", input_type="number", placeholder="0.02 m/s (20 mm/s)"),
            ),
        )
        seer_extension_actions = tuple(
            action
            for action in (
                path_nav,
                coordinate_nav,
                translate,
                turn,
                set_do,
                jack_load,
                jack_unload,
                wait_action,
                camera_dock_preview,
                camera_dock,
            )
            if configured_enabled.get(action.action_type, True)
        )
        # Jack controls are intentionally *not* placed in the SEER TCP/IP
        # extension module.  They are operator-facing vehicle actions and should
        # render beside Request state / Pause / Resume on the dashboard.
        # The actions still remain in ``spec.instant_actions`` and therefore use
        # the exact same VDA5050 instantActions dispatch path.
        module_actions = tuple(
            action
            for action in seer_extension_actions
            if action.action_type not in {
                "seerJackLoad", "seerJackUnload",
                "seerCameraDockPreview", "seerCameraDock",
            }
        )
        camera_actions = tuple(
            action
            for action in (camera_dock_preview, camera_dock)
            if configured_enabled.get(action.action_type, True)
        )
        jack_vehicle_actions = tuple(
            action
            for action in (jack_load, jack_unload)
            if configured_enabled.get(action.action_type, True)
        )
        action_modules = (
            ActionModuleView(
                module="seer_client.tcp_actions",
                title="SEER TCP/IP Actions",
                actions=module_actions,
            ),
        ) if module_actions else ()

        recipe_views = tuple(
            RecipeView(
                action_type=recipe.action_type,
                label=recipe.label or recipe.action_type,
                motion=recipe.motion,
                variables=recipe_variables(recipe),
                step_count=len(recipe.steps),
                cleanup_count=len(recipe.cleanup),
            )
            for recipe in getattr(config, "recipes", ())
            if bool(getattr(recipe, "enabled", True))
        )
        _SEER_RECIPE_ACTION_TYPES[key] = {
            view.action_type for view in recipe_views
        }
        recipe_actions = tuple(
            InstantAction(
                view.action_type,
                view.label,
                motion=view.motion,
                parameters=tuple(
                    ActionParameterSpec(
                        name,
                        required=False,
                        placeholder="비우면 블록에 저장된 기본값 사용",
                    )
                    for name in view.variables
                ),
            )
            for view in recipe_views
        )

        actions = (
            InstantAction("stateRequest", "Request state", motion=False),
            InstantAction("startPause", "Pause", motion=True),
            InstantAction("stopPause", "Resume", motion=True),
            InstantAction("factsheetRequest", "Request factsheet", motion=False),
            InstantAction("cancelOrder", "Order 취소", motion=True),
            InstantAction("clearErrors", "VDA 오류 리셋", motion=False),
            InstantAction("seerCancelActiveAction", "Action 취소", motion=False),
            InstantAction("seerResetActionErrors", "Action 오류 리셋", motion=False),
            InstantAction("seerMotorFaultRecover", "모터 오류 해제 + 활성화", motion=False),
            InstantAction("clearInstantActions", "Action 기록 지우기", motion=False),
            InstantAction("testSound", "Sound test", motion=False),
            InstantAction("stopSound", "Stop sound", motion=False),
            InstantAction("manualDrive", "Manual drive", motion=True),
            InstantAction("manualMove", "Manual move", motion=True),
            InstantAction("manualStop", "Manual stop", motion=False),
            *module_actions,
            *camera_actions,
            InstantAction(
                "seerEmergencySwitch",
                "SEER software emergency switch",
                motion=True,
            ),
            InstantAction("enableMotor", "Enable motor", motion=True),
            InstantAction("disableMotor", "Disable motor", motion=True),
            *recipe_actions,
            # Keep the existing Vehicle actions layout (factsheet + the two
            # recipe shortcuts on row two) and append Jack controls after it.
            *jack_vehicle_actions,
        )
        common = (
            "--config",
            str(self.paths.config_path),
            "--seer-extensions-path",
            str(self.paths.extensions_path),
            "--seer-recipes-path",
            str(self.paths.recipes_path),
            "--id",
            self.serial,
        )
        simulator_smoke = (
            "{py}",
            str(RUN_ADAPTER),
            *common,
            "--simulator",
            "--vehicle-smoke-test",
        )
        real_smoke = ["{py}", str(RUN_ADAPTER), *common]
        if self.vehicle_ip:
            real_smoke.extend(("--vehicle-ip", self.vehicle_ip))
        real_smoke.append("--vehicle-smoke-test")
        prefix = (
            f"{config.mqtt_broker.vda_interface}/"
            f"{config.vehicle.vda_version}/{self.serial}"
        )
        return AdaptorSpec(
            key=key,
            display_name=display_name,
            unit=f"seer-dropin:{self.serial}",
            workdir=self.paths.runtime_dir,
            exec_script=str(RUN_ADAPTER),
            manufacturer="seer",
            serial=self.serial,
            vda_full_version=config.vehicle.vda_full_version,
            topic_prefix=prefix,
            mqtt_host=config.mqtt_broker.host,
            mqtt_port=config.mqtt_broker.port,
            vehicle_host=self.vehicle_ip or "127.0.0.1",
            vehicle_port=self.state_port,
            test_suites=(
                Diagnostic(
                    "unittest: SEER client",
                    (
                        "{py}", "-m", "unittest", "discover", "-s",
                        str(SEER_CLIENT_ROOT / "tests"), "-p", "test_*.py", "-v",
                    ),
                ),
                Diagnostic(
                    "unittest: SEER simulator",
                    (
                        "{py}", "-m", "unittest", "discover", "-s",
                        str(REPO_ROOT / "seer_simulator" / "tests"),
                        "-p", "test_*.py", "-v",
                    ),
                ),
            ),
            diagnostics=(
                Diagnostic(
                    "smoke test (SEER simulator)",
                    simulator_smoke,
                    "Starts five local SEER TCP ports and reads one state snapshot.",
                ),
                Diagnostic(
                    "smoke test (real SEER)",
                    tuple(real_smoke),
                    "Read-only connection and state snapshot from the configured controller.",
                    requires_manual=True,
                ),
            ),
            instant_actions=actions,
            action_modules=action_modules,
            recipes=recipe_views,
        )

    @staticmethod
    def _patch_seer_title() -> None:
        from web import render  # pyright: ignore[reportMissingImports]

        if getattr(render, "_seer_dropin_title_installed", False):
            return
        original = render._model_header_title

        def title(spec):
            if getattr(spec, "manufacturer", "") == "seer":
                return f"SEER Adaptor - {_seer_nickname_ip_label(spec)}"
            return original(spec)

        render._model_header_title = title
        render._seer_dropin_title_installed = True

    @staticmethod
    def _patch_seer_operator_ui() -> None:
        """Extend the imported original renderer without changing it on disk."""

        from web import render  # pyright: ignore[reportMissingImports]
        from web import server  # pyright: ignore[reportMissingImports]

        if getattr(render, "_seer_dropin_operator_ui_installed", False):
            return
        original_live = render._mqtt_live_table
        original_instant_action_cards = render._instant_action_cards
        original_jog = render._jog_card
        original_emergency = render._emergency_forms
        original_poll_script = render._poll_script
        original_nav = render._nav
        original_page = render.page
        original_refresh_secs = render._refresh_secs
        original_run_form = render._run_form
        original_card_action_form = render._card_action_form
        original_detail_page = render.adapter_detail_page
        original_actions_page = render.actions_page
        original_tests_page = render.tests_page
        original_logs_page = render.logs_page
        original_adapter_list_page = render.adapter_list_page
        original_dispatch_get = server.WebUi._dispatch_get
        original_dispatch_post = server.WebUi._dispatch_post

        def adapter_list_page(
            rows, camera_metrics=None, csrf: str = "", q: dict | None = None,
            startup_error: str = "",
        ):
            rows = list(rows)
            seer_rows = [
                row for row in rows
                if getattr(row[0], "manufacturer", "") == "seer"
            ]
            if not seer_rows:
                return original_adapter_list_page(
                    rows,
                    camera_metrics=camera_metrics,
                    csrf=csrf,
                    q=q,
                    startup_error=startup_error,
                )

            body_rows = []
            for spec, metrics, snap in seer_rows:
                ip = str(getattr(spec, "vehicle_host", "") or "-")
                connection = (
                    str(getattr(snap, "connection_state", "") or "-")
                    if snap is not None else "-"
                )
                mode = (
                    str(
                        getattr(snap, "working_state", "")
                        or getattr(snap, "operating_mode", "")
                        or "-"
                    )
                    if snap is not None else "-"
                )
                battery = getattr(snap, "battery_soc", None) if snap is not None else None
                battery_text = "-" if battery is None else f"{float(battery):.0f}%"
                charging = getattr(snap, "charging", None) if snap is not None else None
                charging_text = (
                    "충전 중" if charging is True
                    else "충전 아님" if charging is False
                    else "확인 불가"
                )
                point = (
                    str(getattr(snap, "last_node_id", "") or "-")
                    if snap is not None else "-"
                )
                view = _SEER_MAP_VIEWS.get(getattr(spec, "key", ""), {})
                cache_path = view.get("cache_path")
                map_text = "없음"
                if cache_path is not None:
                    try:
                        cache_file = Path(cache_path)
                        if cache_file.is_file():
                            age = max(0.0, time.time() - cache_file.stat().st_mtime)
                            model = read_map_cache(cache_file)
                            map_name = str(
                                model.get("map_name", "") if isinstance(model, dict) else ""
                            ).strip() or "map"
                            map_text = f"{map_name} · {age:.0f}s 전"
                    except (OSError, ValueError, TypeError):
                        map_text = "확인 불가"
                service = str(getattr(metrics, "active_state", "") or "-")
                key = render.esc(spec.key)
                display_raw = str(
                    getattr(spec, "display_name", "")
                    or getattr(spec, "serial", "")
                    or ip
                )
                display = render.esc(display_raw)
                nickname_form = (
                    f'<form method="post" action="/seer/nickname" '
                    'style="display:flex;gap:6px;align-items:center;margin:0">'
                    f'<input type="hidden" name="csrf_token" value="{render.esc(csrf)}">'
                    f'<input type="hidden" name="key" value="{key}">'
                    f'<input name="nickname" value="{display}" maxlength="40" '
                    'style="width:150px" aria-label="AMR nickname">'
                    '<button class="btn ghost" type="submit">저장</button></form>'
                )
                refresh_form = (
                    '<form method="post" action="/seer/map-refresh" style="margin:0">'
                    f'<input type="hidden" name="csrf_token" value="{render.esc(csrf)}">'
                    f'<input type="hidden" name="key" value="{key}">'
                    '<button class="btn ghost" type="submit">맵 새로고침</button></form>'
                )
                conn_cls = "success" if connection.upper() == "ONLINE" else "danger"
                body_rows.append(
                    '<tr>'
                    f'<td><strong>{display}</strong><div style="margin-top:6px">'
                    f'{nickname_form}</div></td>'
                    f'<td><code>{render.esc(ip)}</code></td>'
                    f'<td>{render._pill(connection, conn_cls)}</td>'
                    f'<td>{render.esc(service)}</td>'
                    f'<td>{render.esc(mode)}</td>'
                    f'<td>{render.esc(battery_text)}</td>'
                    f'<td>{render.esc(charging_text)}</td>'
                    f'<td>{render.esc(point)}</td>'
                    f'<td>{render.esc(map_text)}</td>'
                    f'<td><div style="display:flex;gap:6px;align-items:center;flex-wrap:wrap">'
                    f'<a class="btn" href="/adapter/{key}">선택</a>{refresh_form}</div></td>'
                    '</tr>'
                )

            table = (
                '<div class="section"><h2>SEER AMR 목록</h2>'
                '<p class="muted">AMR은 IP로 구분됩니다. 선택한 AMR 상세 화면에서 '
                'Path Nav, 수동조작, Vehicle actions, Jack, Block Builder를 실행합니다.</p>'
                '<div style="overflow-x:auto"><table>'
                '<tr><th>닉네임</th><th>IP</th><th>연결</th><th>Adapter</th>'
                '<th>상태</th><th>배터리</th><th>충전</th><th>현재 포인트</th><th>맵</th><th>제어</th></tr>'
                + ''.join(body_rows)
                + '</table></div></div>'
            )
            startup_notice = (
                render._error_notice("어댑터 기동 오류", startup_error)
                if startup_error else ""
            )
            body = f"{render._flash(q or {})}{startup_notice}{table}"
            return render.page(
                "adapters",
                render._with_poll(body, render._refresh_secs(q or {})),
            )

        def nav(current=""):
            output = original_nav(current)
            builder_current = ' aria-current="page"' if current == "/recipe-builder" else ""
            io_current = ' aria-current="page"' if current == "/io" else ""
            auto_charge_current = ' aria-current="page"' if current == "/auto-charge" else ""
            vda_current = ' aria-current="page"' if current == "/vda5050" else ""
            mqtt_current = ' aria-current="page"' if current == "/mqtt" else ""
            sql_current = ' aria-current="page"' if current == "/sql" else ""
            links = (
                f'<a class="nav-link" href="/recipe-builder"{builder_current}>Block Builder</a>'
                f'<a class="nav-link" href="/io"{io_current}>IO</a>'
                f'<a class="nav-link" href="/auto-charge"{auto_charge_current}>Auto Charge</a>'
                f'<a class="nav-link" href="/vda5050"{vda_current}>VDA5050</a>'
                f'<a class="nav-link" href="/mqtt"{mqtt_current}>MQTT</a>'
                f'<a class="nav-link" href="/sql"{sql_current}>SQL</a>'
            )
            if len(_SEER_MAP_VIEWS) > 1:
                fleet_current = ' aria-current="page"' if current == "/fleet-map" else ""
                links += f'<a class="nav-link" href="/fleet-map"{fleet_current}>Fleet Map</a>'
            marker = '<a class="nav-link" href="/config"'
            index = output.find(marker)
            return output[:index] + links + output[index:] if index >= 0 else output + links

        def mqtt_page(web, query):
            config_path = Path(
                getattr(web, "_seer_launch_config_path", DEFAULT_LAUNCH_CONFIG_PATH)
            )
            config_error = ""
            try:
                cfg = load_launch_config(config_path, missing_ok=True)
            except (OSError, ValueError) as exc:
                config_error = f"{type(exc).__name__}: {exc}"
                cfg = {"amr_ips": [], "mqtt_host": "127.0.0.1", "mqtt_port": 1883}
            host = str(
                getattr(web, "_seer_mqtt_host", None)
                or cfg.get("mqtt_host", "127.0.0.1")
                or "127.0.0.1"
            ).strip()
            port = int(
                getattr(web, "_seer_mqtt_port", None)
                or cfg.get("mqtt_port", 1883)
                or 1883
            )
            online = _mqtt_endpoint_online(host, port)
            status_text = "ONLINE" if online else "OFFLINE"
            status_class = "success" if online else "danger"
            flash = render._flash(query or {})
            error_html = (
                f'<p class="error-notice">설정 파일 읽기 오류: {render.esc(config_error)}</p>'
                if config_error else ""
            )
            specs = [
                spec for spec in web._specs.values()
                if getattr(spec, "manufacturer", "") == "seer"
            ]
            rows = "".join(
                '<tr>'
                f'<td>{render.esc(_seer_nickname_ip_label(spec))}</td>'
                f'<td><code>{render.esc(getattr(spec, "vehicle_host", "") or "-")}</code></td>'
                f'<td><code>{render.esc(host)}:{port}</code></td>'
                '</tr>'
                for spec in specs
            ) or '<tr><td colspan="3" class="muted">등록된 SEER AMR이 없습니다.</td></tr>'
            local_note = (
                "로컬 MQTT입니다. START_WEBUI 실행 시 127.0.0.1/localhost 브로커가 꺼져 있으면 Mosquitto를 자동 확인·실행합니다."
                if str(host).lower() in {"127.0.0.1", "localhost", "::1"}
                else "원격 MQTT입니다. 원격 브로커는 이 프로그램이 시작/중지하지 않습니다."
            )
            body = (
                flash + error_html
                + '<section class="card"><div class="section-head"><div><h1>MQTT 설정</h1>'
                '<p class="muted">모든 등록 AMR이 사용할 FMS MQTT Broker Host/Port를 설정합니다. 저장값은 다음 BAT 실행에도 유지됩니다.</p></div>'
                f'<span class="status {status_class}"><span class="dot {status_class}"></span>{status_text}</span></div>'
                f'<p class="muted">현재 확인: <code>{render.esc(host)}:{port}</code> · {render.esc(local_note)}</p>'
                '<form method="post" action="/seer/mqtt-settings" autocomplete="off">'
                f'<input type="hidden" name="csrf_token" value="{render.esc(web._csrf)}">'
                '<div class="command-fields">'
                f'<label class="mini-field">MQTT Host<input name="mqtt_host" value="{render.esc(host)}" placeholder="127.0.0.1" required></label>'
                f'<label class="mini-field">MQTT Port<input type="number" name="mqtt_port" min="1" max="65535" value="{port}" required></label>'
                '</div>'
                '<div style="display:flex;gap:8px;flex-wrap:wrap;margin-top:12px">'
                '<button class="btn" type="submit" name="operation" value="test">연결 확인</button>'
                '<button class="btn primary" type="submit" name="operation" value="save">저장 + 현재 Adapter 적용</button>'
                '</div></form>'
                f'<p class="muted" style="margin-top:12px">자동 실행 설정 파일: <code>{render.esc(str(config_path))}</code></p>'
                '</section>'
                '<section class="card"><h2>등록 AMR MQTT 적용 대상</h2><div class="table-wrap"><table>'
                '<thead><tr><th>AMR</th><th>AMR IP</th><th>MQTT Broker</th></tr></thead><tbody>'
                + rows + '</tbody></table></div></section>'
            )
            return render.page("MQTT", body, current="/mqtt")

        def sql_page(web, query):
            bridge = getattr(web, "_seer_sql_bridge", None)
            if bridge is None:
                return render.page(
                    "SQL",
                    '<p class="error-notice">MS-SQL bridge가 초기화되지 않았습니다.</p>',
                    current="/sql",
                )
            status = bridge.status()
            cfg = dict(status.get("config", {}) or {})
            cfg["robot_id"] = "Lab2m"
            seer_specs = [
                spec for spec in web._specs.values()
                if getattr(spec, "manufacturer", "") == "seer"
            ]
            if not str(cfg.get("robot_key", "") or "") and seer_specs:
                cfg["robot_key"] = seer_specs[0].key
            ok_dep, dep_text = bridge.dependency_status()
            connected = bool(status.get("connected", False))
            enabled = bool(status.get("enabled", False))
            conn_text = "CONNECTED" if connected else ("RECONNECTING" if enabled else "DISCONNECTED")
            conn_class = "success" if connected else ("" if enabled else "danger")
            options = "".join(
                f'<option value="{render.esc(spec.key)}"'
                f'{" selected" if str(spec.key) == str(cfg.get("robot_key", "")) else ""}>'
                f'{render.esc(_seer_nickname_ip_label(spec))}</option>'
                for spec in seer_specs
            )
            flash = render._flash(query or {})
            last_error = str(status.get("last_error", "") or "")
            last_message = str(status.get("last_message", "") or "")
            error_html = f'<p class="error-notice">{render.esc(last_error)}</p>' if last_error else ""
            message_html = f'<p class="muted">{render.esc(last_message)}</p>' if last_message else ""
            dep_cls = "success" if ok_dep else "danger"

            # Keep TB_AMR visible all the time. While connected, refresh the
            # actual SQL rows on each 1 s page poll; otherwise show the most
            # recent bridge snapshot so the operator does not lose context.
            live_rows = []
            live_error = ""
            if connected or enabled:
                try:
                    live_rows = bridge.fetch_rows(limit=100)
                except Exception as exc:  # noqa: BLE001 - operator-facing table preview
                    live_error = f"{type(exc).__name__}: {exc}"
            if not live_rows and status.get("row"):
                live_rows = [dict(status.get("row", {}) or {})]
            live_fields = (
                "amr_id", "amr_docking", "amr_move", "amr_moving",
                "amr_move_complete", "amr_currentP", "amr_targetP", "amr_charge",
            )
            sql_field_owner = {
                "amr_id": ("system", "시스템"),
                "amr_docking": ("daekhon", "대곤"),
                "amr_move": ("daekhon", "대곤"),
                "amr_targetP": ("daekhon", "대곤"),
                "amr_moving": ("amr", "AMR"),
                "amr_move_complete": ("amr", "AMR"),
                "amr_currentP": ("amr", "AMR"),
                "amr_charge": ("amr", "AMR"),
            }

            def _sql_owner_cell(name, value):
                owner_cls, owner_text = sql_field_owner.get(name, ("system", "시스템"))
                return (
                    f'<td class="sql-owner-cell sql-owner-{owner_cls}">'
                    f'<span class="sql-live-value">{render.esc(value)}</span>'
                    f'<span class="sql-owner-pill sql-owner-pill-{owner_cls}">{render.esc(owner_text)}</span>'
                    '</td>'
                )

            live_head = "".join(
                f'<th class="sql-owner-head sql-owner-{sql_field_owner.get(name, ("system", ""))[0]}">'
                f'{render.esc(name)}</th>'
                for name in live_fields
            )
            live_body = "".join(
                '<tr>' + ''.join(_sql_owner_cell(name, row.get(name, "")) for name in live_fields) + '</tr>'
                for row in live_rows
            ) or '<tr><td colspan="8" class="muted">아직 TB_AMR 데이터가 없습니다.</td></tr>'

            sql_ui_style = r'''<style>
.sql-owner-cell{white-space:nowrap}.sql-live-value{font-weight:700}.sql-owner-pill{display:inline-block;margin-left:6px;padding:2px 7px;border-radius:999px;font-size:11px;font-weight:800;vertical-align:middle}.sql-owner-pill-daekhon{background:#dbeafe;color:#1d4ed8;border:1px solid #93c5fd}.sql-owner-pill-amr{background:#dcfce7;color:#166534;border:1px solid #86efac}.sql-owner-pill-system{background:#f1f5f9;color:#475569;border:1px solid #cbd5e1}.sql-owner-head.sql-owner-daekhon{box-shadow:inset 0 -3px 0 #3b82f6}.sql-owner-head.sql-owner-amr{box-shadow:inset 0 -3px 0 #22c55e}.sql-owner-head.sql-owner-system{box-shadow:inset 0 -3px 0 #94a3b8}
.sql-owner-legend{display:flex;gap:10px;align-items:center;flex-wrap:wrap;margin:8px 0 0}.sql-handshake-flow{display:flex;align-items:stretch;gap:8px;flex-wrap:wrap;margin-top:14px}.sql-handshake-step{flex:1 1 145px;min-width:145px;padding:12px;border:1px solid #d7dce3;border-radius:12px;background:#fff;position:relative}.sql-handshake-step strong{display:block;margin-bottom:5px}.sql-handshake-step small{display:block;line-height:1.45}.sql-handshake-step.daekhon{border-top:4px solid #3b82f6}.sql-handshake-step.amr{border-top:4px solid #22c55e}.sql-handshake-step.active{outline:3px solid rgba(245,158,11,.30);background:#fffbeb}.sql-handshake-step.done{opacity:.72}.sql-handshake-arrow{display:flex;align-items:center;font-size:22px;font-weight:900;color:#64748b}.sql-interlock-banner{padding:13px 15px;border-radius:12px;border:1px solid #cbd5e1;background:#f8fafc;font-weight:700;line-height:1.55}.sql-interlock-banner.ready{background:#f0fdf4;border-color:#86efac;color:#166534}.sql-interlock-banner.busy{background:#eff6ff;border-color:#93c5fd;color:#1d4ed8}.sql-interlock-banner.wait{background:#fffbeb;border-color:#fcd34d;color:#92400e}.sql-interlock-banner.blocked{background:#fef2f2;border-color:#fca5a5;color:#991b1b}.sql-interlock-meta{display:block;font-size:12px;font-weight:500;margin-top:4px;opacity:.85}
@media(max-width:900px){.sql-handshake-arrow{display:none}.sql-handshake-step{flex-basis:45%}}
</style>'''
            live_table = (
                sql_ui_style + '<section class="card"><div class="section-head"><div><h2>TB_AMR 실시간 테이블</h2>'
                '<p class="muted">DB 원본 행을 0.5초마다 별도로 다시 읽어 표 셀을 직접 갱신합니다. 입력창에 포커스가 있어도 멈추지 않습니다.</p>'
                '<div class="sql-owner-legend"><span class="sql-owner-pill sql-owner-pill-daekhon">대곤 쓰기값</span><span class="sql-owner-pill sql-owner-pill-amr">AMR/Lab2M 쓰기값</span><span class="sql-owner-pill sql-owner-pill-system">시스템</span></div></div>'
                f'<span id="sql-live-connection" class="status {conn_class}"><span class="dot {conn_class}"></span>{render.esc(conn_text)}</span></div>'
                + (f'<p class="error-notice">{render.esc(live_error)}</p>' if live_error else '')
                + '<div class="table-wrap"><table><thead><tr>' + live_head + '</tr></thead><tbody id="sql-live-body">'
                + live_body + '</tbody></table></div>'
                + '<p class="muted" id="sql-live-stamp">실시간 표 갱신 대기</p></section>'
            )

            robot_key = str(cfg.get("robot_key", "") or "")
            robot_state = _sql_bridge_state(web, robot_key) if robot_key else {}
            emergency_raw = str(robot_state.get("emergency", "") or "").strip().upper()
            emergency_active = bool(emergency_raw and emergency_raw not in {"NONE", "FALSE", "0"})
            estop_label = "비상정지 해제" if emergency_active else "비상정지"
            estop_style = (
                "background:#13795b;color:#fff;border-color:#46d7a4;"
                if emergency_active else
                "background:#b4232f;color:#fff;border-color:#ff7b86;"
            )
            emergency_card = (
                '<section class="card"><h2>SQL 제어 비상정지</h2>'
                '<p class="muted">이 버튼은 SQL 연결 상태와 관계없이 사용할 수 있습니다. '
                '누르면 먼저 SQL 자동제어를 끊고 선택한 AMR의 SEER 비상정지 스위치를 실행합니다.</p>'
                '<form method="post" action="/sql">'
                f'<input type="hidden" name="csrf_token" value="{render.esc(web._csrf)}">'
                f'<input type="hidden" name="robot_key" value="{render.esc(robot_key)}">'
                '<input type="hidden" name="operation" value="emergency_switch">'
                f'<button class="btn estop" style="{estop_style}" type="submit">{render.esc(estop_label)}</button>'
                f'<span class="muted" style="margin-left:10px">현재 Emergency: {render.esc(emergency_raw or "NONE")}</span>'
                '</form></section>'
            )

            sql_server_value = render.esc(str(cfg.get("server", r"localhost\SQLEXPRESS") or r"localhost\SQLEXPRESS"))
            form = (
                '<section class="card"><div class="section-head"><div><h1>MS-SQL · DB_AMR / TB_AMR</h1>'
                '<p class="muted">SQL은 <strong>amr_id=Lab2m</strong> 한 행만 사용합니다. Daekhon은 <code>amr_move</code>/<code>amr_targetP</code>/<code>amr_docking</code>을 쓰고, '
                'Lab2M은 <code>amr_moving</code>/<code>amr_move_complete</code>/<code>amr_currentP</code>/<code>amr_charge</code>만 씁니다. '
                '도착하면 Lab2M은 <code>complete=True</code>를 유지하고, Daekhon이 <code>move=False</code> + <code>targetP=빈값</code>으로 ACK하면 그때 <code>complete=False</code>로 내립니다.</p></div>'
                f'<span class="status {conn_class}"><span class="dot {conn_class}"></span>{render.esc(conn_text)}</span></div>'
                f'{error_html}{message_html}'
                '<p class="ok"><strong>메뉴 이동 가능</strong> · SQL 연결 중에도 다른 메뉴를 자유롭게 볼 수 있습니다. '
                '다만 AMR에 수동 명령을 보내면 확인창이 뜨며, 확인 시 SQL 연결을 먼저 끊고 수동 명령을 전송합니다.</p>'
                f'<p class="tele {dep_cls}"><span>Python / ODBC</span><strong>{"READY" if ok_dep else "NOT READY"}</strong><small>{render.esc(dep_text)}</small></p>'
                '<form method="post" action="/sql" autocomplete="off">'
                f'<input type="hidden" name="csrf_token" value="{render.esc(web._csrf)}">'
                '<div class="command-fields">'
                '<label class="mini-field">Lab2m에 연결할 실제 AMR<select name="robot_key" required>' + options + '</select></label>'
                '<label class="mini-field">DB amr_id<input value="Lab2m" readonly></label>'
                '<input type="hidden" name="robot_id" value="Lab2m">'
                '<label class="mini-field">SQL Dock 도킹 방식<select name="camera_dock_mode">'
                f'<option value="marker_charge_creep"{" selected" if cfg.get("camera_dock_mode", "marker_charge_creep") not in ("marker_pin_insert", "marker_two_stage", "marker_reapproach", "marker_heading_align") else ""}>3번 · 기존 직진</option>'
                f'<option value="marker_pin_insert"{" selected" if cfg.get("camera_dock_mode") == "marker_pin_insert" else ""}>4번 · 핀 삽입 보정</option>'
                f'<option value="marker_two_stage"{" selected" if cfg.get("camera_dock_mode") == "marker_two_stage" else ""}>5번 · 두 정답 1차→2차 도킹</option>'
                f'<option value="marker_reapproach"{" selected" if cfg.get("camera_dock_mode") == "marker_reapproach" else ""}>6번 · 1회 복귀 후 재도킹</option>'
                f'<option value="marker_heading_align"{" selected" if cfg.get("camera_dock_mode") == "marker_heading_align" else ""}>7번 · 맵 시작각 정렬 → 3번 도킹</option>'
                '</select></label>'
                f'<label class="mini-field">SQL Server / Instance<input name="server" value="{sql_server_value}" placeholder="localhost\\SQLEXPRESS" required></label>'
                f'<label class="mini-field">Port<input type="number" name="port" min="1" max="65535" value="{render.esc(cfg.get("port", 1433))}" required></label>'
                f'<label class="mini-field">Database<input name="database" value="{render.esc(cfg.get("database", "DB_AMR"))}" required></label>'
                f'<label class="mini-field">Table<input name="table" value="{render.esc(cfg.get("table", "TB_AMR"))}" required></label>'
                f'<label class="mini-field">Schema<input name="schema" value="{render.esc(cfg.get("schema", "dbo"))}" required></label>'
                f'<label class="mini-field">Poll (초)<input type="number" name="poll_interval_sec" min="0.2" max="60" step="0.1" value="{render.esc(cfg.get("poll_interval_sec", 0.5))}" required></label>'
                f'<label class="mini-field">이동 Timeout (초)<input type="number" name="command_timeout_sec" min="10" max="86400" step="1" value="{render.esc(cfg.get("command_timeout_sec", 900))}" required></label>'
                '<label class="mini-field">완료 신호 해제<input value="Daekhon ACK까지 True 유지" readonly></label>'
                f'<label class="mini-field">SQL User<input name="username" value="{render.esc(cfg.get("username", ""))}" placeholder="SQL 인증 시에만"></label>'
                '<label class="mini-field">SQL Password<input type="password" name="password" placeholder="Windows 인증에서는 비움"></label>'
                f'<label class="mini-field">ODBC Driver<input name="driver" value="{render.esc(cfg.get("driver", "ODBC Driver 18 for SQL Server"))}" required></label>'
                '</div>'
                f'<label class="confirm"><input type="checkbox" name="windows_auth"{" checked" if bool(cfg.get("windows_auth", True)) else ""}> Windows 인증</label>'
                f'<label class="confirm"><input type="checkbox" name="encrypt"{" checked" if bool(cfg.get("encrypt", True)) else ""}> Encrypt</label>'
                f'<label class="confirm"><input type="checkbox" name="trust_server_certificate"{" checked" if bool(cfg.get("trust_server_certificate", True)) else ""}> Trust Server Certificate</label>'
                '<div style="display:flex;gap:8px;flex-wrap:wrap;margin-top:12px">'
                '<button class="btn" type="submit" name="operation" value="test">연결 테스트</button>'
                '<button class="btn" type="submit" name="operation" value="create_test_db">DB_AMR + TB_AMR 자동 생성</button>'
                '<button class="btn" type="submit" name="operation" value="create_table">현재 DB에 TB_AMR 생성</button>'
                '<button class="btn danger" type="submit" name="operation" value="reset_lab2m" onclick="return confirm(&quot;Daekhon 명령 필드만 초기화합니다: amr_move=0, amr_targetP=빈값. docking/moving/complete/currentP/charge는 유지됩니다.&quot;)">명령 필드 초기화</button>'
                '<button class="btn primary" type="submit" name="operation" value="connect">Connect / 자동동기화</button><span class="muted" style="align-self:center">설정은 webui_launch_config.json에 저장되며 다음 실행부터 자동 연결됩니다.</span>'
                '<button class="btn danger" type="submit" name="operation" value="disconnect">Disconnect</button>'
                '</div></form></section>'
            )

            mapping_card = (
                '<section class="card"><h2>Lab2m ↔ 실제 AMR 연결</h2>'
                '<p class="muted">위의 <strong>Lab2m에 연결할 실제 AMR</strong>에서 로봇을 선택하고 Connect를 누르면, '
                'DB에서는 항상 <code>amr_id=Lab2m</code> 한 행만 사용하면서 선택한 실제 AMR의 DO5/이동상태/현재 Point/SOC를 동기화합니다. '
                'Daekhon이 Lab2m 행에 <code>amr_move=1</code>과 targetP를 쓰면 그 선택된 AMR에 Path Nav를 보냅니다.</p>'
                '</section>'
            )

            active = dict(status.get("active", {}) or status.get('auto_dock_sync',{}) or {})
            active_rows = "".join(
                f'<tr><th>{render.esc(k)}</th><td>{render.esc(v)}</td></tr>'
                for k, v in active.items()
            )
            active_html = (
                '<section class="card"><h2>현재 SQL 이동 명령</h2><div class="table-wrap"><table><tbody id="sql-live-active-body">'
                + (active_rows or '<tr><td class="muted">실행 중인 DB 이동 명령이 없습니다.</td></tr>')
                + '</tbody></table></div></section>'
            )

            events = list(status.get("events", ()) or ())
            log_rows = "".join(
                '<tr>'
                f'<td><code>{render.esc(item.get("time", ""))}</code></td>'
                f'<td>{render.esc(item.get("level", ""))}</td>'
                f'<td><strong>{render.esc(item.get("event", ""))}</strong></td>'
                f'<td>{render.esc(item.get("message", ""))}</td>'
                '</tr>'
                for item in events[:100]
            ) or '<tr><td colspan="4" class="muted">로그 없음</td></tr>'
            logs_html = (
                '<section class="card"><h2>SQL / AMR 동작 로그</h2>'
                f'<p class="muted">파일 로그: <code>{render.esc(status.get("log_path", ""))}</code></p>'
                '<div class="table-wrap"><table><thead><tr><th>시간</th><th>Level</th><th>Event</th><th>내용</th></tr></thead><tbody id="sql-live-log-body">'
                + log_rows + '</tbody></table></div></section>'
            )

            ignored_target = str(status.get("ignored_command_target", "") or "")
            initial_row = dict(live_rows[0] if live_rows else status.get("row", {}) or {})
            from .sql_bridge import _as_bool as sql_bit
            initial_docking = sql_bit(initial_row.get("amr_docking", False))
            initial_move = sql_bit(initial_row.get("amr_move", False))
            initial_complete = sql_bit(initial_row.get("amr_move_complete", False))
            initial_target = str(initial_row.get("amr_targetP", "") or "")
            failure=dict(status.get('command_failure',{}) or {})
            failed_dock = status.get("failed_dock_command") or {}
            automatic=dict(status.get('auto_dock_sync',{}) or {})
            if initial_move and initial_target.strip().casefold() == "dock" and failed_dock.get("completed_move_target"):
                interlock_class = "wait"
                interlock_text = (
                    f"{failed_dock['completed_move_target']} 도착 확인 · 새 SQL Dock 요청 · 시작 조건 확인 중"
                )
            elif initial_move and initial_target.strip().casefold() == "dock" and failed_dock:
                interlock_class = "wait"
                interlock_text = (
                    f"SQL Dock 실패 · 재실행 차단 · {failed_dock.get('reason', '')} · "
                    f"{failed_dock.get('message', '')} · 다른 목표 도착 또는 move=False + targetP=빈값 확인 후 새 Dock 요청"
                )
            elif automatic.get('state')=='COMPLETE' and not automatic.get('sql_requested'):
                interlock_class='wait'
                interlock_text='자동충전 도킹 완료 · complete=True 유지 · 확인 후 complete=False 초기화 또는 다음 목적지 명령'
            elif automatic.get('state')=='RUNNING':
                interlock_class='busy'
                interlock_text='자동충전 도킹 진행 중 · SQL 표에 같은 작업 반영 · 중복 Dock 전송 없음'
            elif initial_docking:
                interlock_class='wait'
                interlock_text='현재 수신 docking=True · 전달 보류, 다음 수신 행에서 다시 판단합니다.'
            elif ignored_target and initial_move and initial_target and time.time()<float(failure.get('retry_at',0.)):
                interlock_class='wait'
                interlock_text=f"현재 docking=False · 명령 처리 재검사 대기: {failure.get('reason','실패')} · {failure.get('message','상세 로그 확인')}"
            elif initial_complete:
                interlock_class = "wait"
                interlock_text = "도착 완료 · complete=True 유지 중입니다. Daekhon ACK(move=False + targetP=빈값)를 기다립니다."
            elif initial_move and initial_target:
                interlock_class = "busy"
                interlock_text = f"이동 명령 처리 중 · targetP={initial_target}"
            else:
                interlock_class = "ready"
                interlock_text = "이동 허용 상태 · docking=False이며 새 Daekhon 이동 명령을 받을 수 있습니다."

            interlock_html = (
                '<section class="card"><div class="section-head"><div><h2>이동 인터록 / 명령 수락 상태</h2>'
                '<p class="muted">docking 인터록과 complete ACK 상태를 실시간으로 판단해, 이동 명령이 왜 실행/무시되는지 표시합니다.</p></div></div>'
                f'<div id="sql-interlock-banner" class="sql-interlock-banner {interlock_class}">{render.esc(interlock_text)}'
                '<span class="sql-interlock-meta" id="sql-interlock-meta">실시간 SQL 값 기준</span></div>'
                '<details><summary>명령 판정 근거 · 수신값 / 실제 실패 사유</summary>'
                '<pre id="sql-command-debug" style="white-space:pre-wrap"></pre></details></section>'
            )

            contract = (
                '<section class="card"><h2>Daekhon ↔ AMR SQL 역할 분리</h2>'
                '<p class="muted"><strong>Daekhon은 명령 3개만 쓰고, AMR/Lab2M은 상태 4개만 씁니다.</strong> '
                '서로 상대방 소유 컬럼을 임의로 변경하지 않습니다. SQL BIT 값은 True / False 기준입니다.</p>'
                '<div class="sql-owner-legend"><span class="sql-owner-pill sql-owner-pill-daekhon">대곤 소유</span><span class="sql-owner-pill sql-owner-pill-amr">AMR/Lab2M 소유</span><span class="sql-owner-pill sql-owner-pill-system">시스템</span></div>'
                '<div class="table-wrap" style="margin-top:10px"><table><thead><tr><th>Column</th><th>쓰기 주체</th><th>의미 / 규칙</th></tr></thead><tbody>'
                '<tr><td>amr_id</td><td><span class="sql-owner-pill sql-owner-pill-system">시스템</span></td><td>대상 AMR 식별값 · 기본 Lab2m</td></tr>'
                '<tr><td>amr_move</td><td><span class="sql-owner-pill sql-owner-pill-daekhon">대곤</span></td><td>True=새 이동 명령, False=대기/완료 ACK. AMR/Lab2M은 이 값을 변경하지 않음</td></tr>'
                '<tr><td>amr_targetP</td><td><span class="sql-owner-pill sql-owner-pill-daekhon">대곤</span></td><td>이동 목적지(CP4, LM3 등). 완료 ACK 시 Daekhon이 빈값으로 변경</td></tr>'
                '<tr><td>amr_docking</td><td><span class="sql-owner-pill sql-owner-pill-daekhon">대곤</span></td><td>False=이동 허용, True=도킹 상태/이동 금지. True 상태에서 들어온 이동 명령은 AMR이 무시하며 이 값을 변경하지 않음</td></tr>'
                '<tr><td>amr_moving</td><td><span class="sql-owner-pill sql-owner-pill-amr">AMR</span></td><td>True=AMR 실제 이동 중, False=정지/도착 상태</td></tr>'
                '<tr><td>amr_move_complete</td><td><span class="sql-owner-pill sql-owner-pill-amr">AMR</span></td><td>목적지 도착 시 True. SQL CP 추가전진이 적용된 경우 추가전진까지 완료된 뒤 True. Daekhon이 move=False + targetP=빈값으로 ACK할 때까지 True 유지하고, ACK 확인 후 False</td></tr>'
                '<tr><td>amr_currentP</td><td><span class="sql-owner-pill sql-owner-pill-amr">AMR</span></td><td>AMR이 보고하는 최신 현재 Point를 실시간 갱신</td></tr>'
                '<tr><td>amr_charge</td><td><span class="sql-owner-pill sql-owner-pill-amr">AMR</span></td><td>AMR 실제 배터리 SOC(%)</td></tr>'
                '</tbody></table></div>'
                '<h3 style="margin:18px 0 4px">정상 이동 Handshake</h3>'
                '<div class="sql-handshake-flow" id="sql-handshake-flow">'
                '<div class="sql-handshake-step daekhon" id="sql-hs-1"><strong>① 대곤 · 명령</strong><small>docking=False<br>targetP=목적지<br>move=True</small></div>'
                '<div class="sql-handshake-arrow">→</div>'
                '<div class="sql-handshake-step amr" id="sql-hs-2"><strong>② AMR · 이동</strong><small>moving=True<br>Path Nav 실행</small></div>'
                '<div class="sql-handshake-arrow">→</div>'
                '<div class="sql-handshake-step amr" id="sql-hs-3"><strong>③ AMR · 도착</strong><small>moving=False<br>complete=True 유지</small></div>'
                '<div class="sql-handshake-arrow">→</div>'
                '<div class="sql-handshake-step daekhon" id="sql-hs-4"><strong>④ 대곤 · ACK</strong><small>complete=True 확인<br>move=False<br>targetP=빈값</small></div>'
                '<div class="sql-handshake-arrow">→</div>'
                '<div class="sql-handshake-step amr" id="sql-hs-5"><strong>⑤ AMR · 리셋</strong><small>ACK 확인 후<br>complete=False<br>다음 명령 대기</small></div>'
                '</div>'
                '<p class="muted" style="margin-top:12px"><strong>Docking 인터록:</strong> docking=True이면 move=True와 targetP가 들어와도 이동 명령을 AMR에 보내지 않습니다. '
                '매번 현재 SQL 행으로 다시 판단하므로 docking=False이면 현재 move/targetP를 검사합니다. '
                '이전 거절 기록은 현재 False를 막지 않으며, 전송 실패는 5초 뒤 재검사합니다. 진행 중인 동일 작업은 중복 실행하지 않습니다.</p>'
                '<p class="ok"><strong>Daekhon 명령 테스트는 별도 프로그램으로 분리했습니다.</strong> '
                '<code>START_DAEKHON_TEST_UI.bat</code>에서 Daekhon 소유 컬럼을 제어하고, '
                '이 WebUI에서는 AMR 제어/상태 갱신과 SQL Handshake 로그를 확인하세요.</p>'
                '</section>'
            )
            sql_live_script = r'''<script>(function(){
const fields=["amr_id","amr_docking","amr_move","amr_moving","amr_move_complete","amr_currentP","amr_targetP","amr_charge"];
const owners={amr_id:["system","시스템"],amr_docking:["daekhon","대곤"],amr_move:["daekhon","대곤"],amr_targetP:["daekhon","대곤"],amr_moving:["amr","AMR"],amr_move_complete:["amr","AMR"],amr_currentP:["amr","AMR"],amr_charge:["amr","AMR"]};
let inflight=false,lastRowSig="",lastEventSig="",lastActiveSig="";
function asBool(v){return v===true||v===1||String(v).toLowerCase()==="true"||String(v)==="1";}
function cell(k,v){const td=document.createElement("td"),meta=owners[k]||["system","시스템"],val=document.createElement("span"),tag=document.createElement("span");td.className="sql-owner-cell sql-owner-"+meta[0];val.className="sql-live-value";val.textContent=(v===null||v===undefined)?"":String(v);tag.className="sql-owner-pill sql-owner-pill-"+meta[0];tag.textContent=meta[1];td.appendChild(val);td.appendChild(tag);return td;}
function renderRows(p){const body=document.getElementById("sql-live-body");if(!body)return;const rows=(p&&Array.isArray(p.rows))?p.rows:[];const sig=JSON.stringify(rows);if(sig===lastRowSig)return;lastRowSig=sig;body.textContent="";if(!rows.length){const tr=document.createElement("tr"),td=document.createElement("td");td.colSpan=8;td.className="muted";td.textContent="아직 TB_AMR 데이터가 없습니다.";tr.appendChild(td);body.appendChild(tr);return;}rows.forEach(function(r){const tr=document.createElement("tr");fields.forEach(function(k){tr.appendChild(cell(k,r[k]));});body.appendChild(tr);});}
function renderInterlock(p){
 const banner=document.getElementById("sql-interlock-banner"),meta=document.getElementById("sql-interlock-meta");if(!banner)return;
 const r=(p&&p.rows&&p.rows[0])||{},failure=(p&&p.command_failure)||{},docking=asBool(r.amr_docking),move=asBool(r.amr_move),moving=asBool(r.amr_moving),complete=asBool(r.amr_move_complete),target=String(r.amr_targetP||"");
 let cls="ready",msg="현재 docking=False · 현재 수신 행 기준으로 새 명령을 판단합니다.";
 const automatic=(p&&p.auto_dock_sync)||{};
 const failedDock=(p&&p.failed_dock_command)||{};
 if(move&&target.trim().toLowerCase()==="dock"&&failedDock.completed_move_target){cls="wait";msg=String(failedDock.completed_move_target)+" 도착 확인 · 새 SQL Dock 요청 · 시작 조건 확인 중";}
 else if(move&&target.trim().toLowerCase()==="dock"&&failedDock.reason){cls="wait";msg="SQL Dock 실패 · 재실행 차단 · "+failedDock.reason+" · "+String(failedDock.message||"")+" · 다른 목표 도착 또는 move=False + targetP=빈값 확인 후 새 Dock 요청";}
 else if(automatic.state==="COMPLETE"&&!automatic.sql_requested){cls="wait";msg="자동충전 도킹 완료 · complete=True 유지 · 확인 후 complete=False 초기화 또는 다음 목적지 명령";}
 else if(automatic.state==="RUNNING"){cls="busy";msg="자동충전 도킹 진행 중 · SQL 표에 같은 작업 반영 · 중복 Dock 전송 없음";}
 else if(complete){cls="wait";msg="complete=True 유지 · Daekhon ACK(move=False + targetP=빈값) 대기";}
 else if(docking){cls="wait";msg="현재 수신 docking=True · 전달 보류, 다음 수신 행에서 다시 판단합니다.";}
 else if(move&&target&&Date.now()/1000<Number(failure.retry_at||0)){cls="wait";msg="현재 docking=False · 명령 재검사 대기: "+String(failure.reason||"실패")+" · "+String(failure.message||"");}
 else if(moving){cls="busy";msg="AMR 이동 중 · targetP="+(target||"-");}
 else if(move&&target){cls="busy";msg="현재 docking=False · 현재 명령 수락/처리 검사 중 · targetP="+target;}
 banner.className="sql-interlock-banner "+cls;banner.firstChild.nodeValue=msg;
 if(meta)meta.textContent="현재값: docking="+String(docking)+" · move="+String(move)+" · moving="+String(moving)+" · complete="+String(complete)+" · targetP="+(target||"빈값");
 const dbg=document.getElementById("sql-command-debug");if(dbg)dbg.textContent=JSON.stringify({current_row:r,last_received_row:(p&&p.last_received_row)||{},current_failure:failure,failed_dock_command:failedDock,last_failure:(p&&p.last_command_failure)||{},auto_dock_sync:(p&&p.auto_dock_sync)||{}},null,2);
}
function renderHandshake(p){const r=(p&&p.rows&&p.rows[0])||{},d=asBool(r.amr_docking),m=asBool(r.amr_move),mv=asBool(r.amr_moving),c=asBool(r.amr_move_complete),t=String(r.amr_targetP||""),ignored=String((p&&p.ignored_command_target)||"");for(let i=1;i<=5;i++){const el=document.getElementById("sql-hs-"+i);if(el)el.classList.remove("active","done");}if(c&&(!m&&!t)){const el=document.getElementById("sql-hs-4");if(el)el.classList.add("active");return;}if(c){const el=document.getElementById("sql-hs-3");if(el)el.classList.add("active");return;}if(mv){const el=document.getElementById("sql-hs-2");if(el)el.classList.add("active");return;}if(m&&t&&!d){const el=document.getElementById("sql-hs-1");if(el)el.classList.add("active");return;}if(!c&&!m&&!t){const el=document.getElementById("sql-hs-5");if(el)el.classList.add("active");}}
function renderActive(p){const body=document.getElementById("sql-live-active-body");if(!body)return;const raw=(p&&p.active)||{},a=Object.keys(raw).length?raw:((p&&p.auto_dock_sync)||{});const sig=JSON.stringify(a);if(sig===lastActiveSig)return;lastActiveSig=sig;body.textContent="";const keys=Object.keys(a);if(!keys.length){const tr=document.createElement("tr"),td=document.createElement("td");td.className="muted";td.textContent="실행 중인 DB 이동 명령이 없습니다.";tr.appendChild(td);body.appendChild(tr);return;}keys.forEach(function(k){const tr=document.createElement("tr"),th=document.createElement("th"),td=document.createElement("td");th.textContent=k;td.textContent=(a[k]===null||a[k]===undefined)?"":String(a[k]);tr.appendChild(th);tr.appendChild(td);body.appendChild(tr);});}
function renderEvents(p){const body=document.getElementById("sql-live-log-body");if(!body)return;const ev=(p&&Array.isArray(p.events))?p.events:[];const sig=JSON.stringify(ev);if(sig===lastEventSig)return;lastEventSig=sig;body.textContent="";if(!ev.length){const tr=document.createElement("tr"),td=document.createElement("td");td.colSpan=4;td.className="muted";td.textContent="로그 없음";tr.appendChild(td);body.appendChild(tr);return;}ev.slice(0,100).forEach(function(e){const tr=document.createElement("tr");[e.time,e.level,e.event,e.message].forEach(function(v,i){const td=document.createElement("td");if(i===0){const c=document.createElement("code");c.textContent=v||"";td.appendChild(c);}else if(i===2){const b=document.createElement("strong");b.textContent=v||"";td.appendChild(b);}else td.textContent=v||"";tr.appendChild(td);});body.appendChild(tr);});}
function renderLive(p){renderRows(p);renderActive(p);renderEvents(p);renderInterlock(p);renderHandshake(p);const badge=document.getElementById("sql-live-connection");if(badge){const ok=!!(p&&p.connected),en=!!(p&&p.enabled);badge.className="status "+(ok?"success":(en?"":"danger"));badge.textContent="";const d=document.createElement("span");d.className="dot "+(ok?"success":(en?"":"danger"));badge.appendChild(d);badge.appendChild(document.createTextNode(ok?"CONNECTED":(en?"RECONNECTING":"DISCONNECTED")));}const st=document.getElementById("sql-live-stamp");if(st){const cp=(p&&p.rows&&p.rows[0])?p.rows[0].amr_currentP:"-";const age=(p&&p.last_cycle_at)?Math.max(0,(Date.now()/1000)-Number(p.last_cycle_at)).toFixed(2):"-";st.textContent="마지막 표 갱신: "+new Date().toLocaleTimeString()+" · currentP="+String(cp||"-")+" · SQL cycle age="+age+"s";}}
function pollSqlLive(){if(inflight)return;inflight=true;fetch("/sql/live.json?_t="+Date.now(),{cache:"no-store",credentials:"same-origin"}).then(function(r){return r.ok?r.json():Promise.reject();}).then(renderLive).catch(function(){}).finally(function(){inflight=false;});}
pollSqlLive();window.setInterval(pollSqlLive,250);
})();</script>'''

            body = flash + form + mapping_card + emergency_card + live_table + interlock_html + active_html + logs_html + contract + sql_live_script
            return render.page(
                "SQL",
                body,
                current="/sql",
            )

        def _docking_runtime_paths(web, key: str):
            binding = getattr(web, "_seer_member_bindings", {}).get(str(key), {})
            runtime_raw = str(binding.get("runtime_dir", "") or "").strip() if isinstance(binding, Mapping) else ""
            if not runtime_raw:
                return None, None
            runtime_dir = Path(runtime_raw)
            return runtime_dir / "seer-docking-status.json", runtime_dir / "seer-docking-preview.jpg"

        def _docking_robot_ip(web, key: str) -> str:
            binding = getattr(web, "_seer_member_bindings", {}).get(str(key), {})
            if isinstance(binding, Mapping):
                value = str(binding.get("vehicle_ip", "") or "").strip()
                if value:
                    return value
            spec = getattr(web, "_specs", {}).get(str(key))
            value = str(getattr(spec, "vehicle_host", "") or "").strip() if spec is not None else ""
            return value or "simulator"

        def _docking_password_matches(web, supplied_password: str) -> bool:
            credential = getattr(web, "_cred", None)
            expected_password = str(getattr(credential, "password", "") or "")
            supplied = str(supplied_password or "")
            return bool(expected_password) and hmac.compare_digest(
                supplied.encode("utf-8"), expected_password.encode("utf-8")
            )

        def _docking_profile_context(web, key: str):
            status_path, _preview_path = _docking_runtime_paths(web, key)
            robot_ip = _docking_robot_ip(web, key)
            base_path = SEER_CLIENT_ROOT / "config" / "docking.json"
            base_cfg = json.loads(base_path.read_text(encoding="utf-8"))
            default_profile = profile_from_base_config(base_cfg, robot_ip=robot_ip)
            if status_path is None:
                return {
                    "robot_ip": robot_ip,
                    "profile_path": None,
                    "model_path": None,
                    "profile": None,
                    "editable": default_profile,
                    "effective": merge_docking_profile(base_cfg, None),
                    "error": "runtime directory unavailable",
                }
            runtime_dir = Path(status_path).parent
            profile_path = docking_profile_path(runtime_dir)
            model_path = docking_model_path(runtime_dir)
            profile = None
            effective_profile = None
            error = ""
            try:
                profile = load_docking_profile(profile_path, expected_robot_ip=robot_ip)
                if profile is not None:
                    effective_profile = profile_with_model_file(profile, profile_path=profile_path)
            except (OSError, ValueError, json.JSONDecodeError, TimeoutError) as exc:
                error = f"{type(exc).__name__}: {exc}"
            effective = merge_docking_profile(base_cfg, effective_profile if effective_profile is not None else profile) if profile is not None else merge_docking_profile(base_cfg, None)
            return {
                "robot_ip": robot_ip,
                "profile_path": profile_path,
                "model_path": model_path,
                "profile": profile,
                "effective_profile": effective_profile,
                "editable": effective_profile if effective_profile is not None else (profile if profile is not None else default_profile),
                "effective": effective,
                "error": error,
            }

        def _decorate_docking_profile_status(web, key: str, payload: Mapping[str, object]):
            output = dict(payload)
            try:
                context = _docking_profile_context(web, key)
                cfg = context.get("effective", {})
                model = cfg.get("robot_model", {}) if isinstance(cfg, Mapping) else {}
                camera = cfg.get("camera", {}) if isinstance(cfg, Mapping) else {}
                mount = cfg.get("camera_mount", {}) if isinstance(cfg, Mapping) else {}
                xyz = list(mount.get("xyz_m", (0.0, 0.0, 0.0))) if isinstance(mount, Mapping) else [0.0, 0.0, 0.0]
                rpy = list(mount.get("rpy_deg", (0.0, 0.0, 0.0))) if isinstance(mount, Mapping) else [0.0, 0.0, 0.0]
                while len(xyz) < 3:
                    xyz.append(0.0)
                while len(rpy) < 3:
                    rpy.append(0.0)
                output.update({
                    "docking_profile_applied": bool(context.get("profile")),
                    "docking_profile_robot_ip": str(context.get("robot_ip", "") or ""),
                    "docking_profile_error": str(context.get("error", "") or ""),
                    "docking_profile_updated_at": (context.get("profile") or {}).get("updated_at") if isinstance(context.get("profile"), Mapping) else None,
                    "robot_model_name": str(model.get("name", "") or "") if isinstance(model, Mapping) else "",
                    "robot_model_geometry_source": str(model.get("geometry_source", "") or "") if isinstance(model, Mapping) else "",
                    "robot_model_file_name": str(model.get("model_file_name", "") or "") if isinstance(model, Mapping) else "",
                    "robot_model_file_sha256": str(model.get("model_file_sha256", "") or "") if isinstance(model, Mapping) else "",
                    "robot_model_file_size_bytes": int(model.get("model_file_size_bytes", 0) or 0) if isinstance(model, Mapping) else 0,
                    "camera_serial_profile": str(camera.get("serial", "") or "") if isinstance(camera, Mapping) else "",
                    "camera_rotation_deg": int(camera.get("rotation_deg", 0) or 0) if isinstance(camera, Mapping) else 0,
                    "camera_mount_x_m": float(xyz[0]),
                    "camera_mount_y_m": float(xyz[1]),
                    "camera_mount_z_m": float(xyz[2]),
                    "camera_mount_roll_deg": float(rpy[0]),
                    "camera_mount_pitch_deg": float(rpy[1]),
                    "camera_mount_yaw_deg": float(rpy[2]),
                    "chassis_head_m": float(model.get("chassis_head_m", 0.4791)) if isinstance(model, Mapping) else 0.4791,
                    "chassis_tail_m": float(model.get("chassis_tail_m", 0.4791)) if isinstance(model, Mapping) else 0.4791,
                    "chassis_width_m": float(model.get("chassis_width_m", 0.593)) if isinstance(model, Mapping) else 0.593,
                    "rotation_center_x_m": float(model.get("rotation_center_x_m", 0.0)) if isinstance(model, Mapping) else 0.0,
                    "rotation_center_y_m": float(model.get("rotation_center_y_m", 0.0)) if isinstance(model, Mapping) else 0.0,
                })
            except Exception as exc:
                output["docking_profile_error"] = f"{type(exc).__name__}: {exc}"
            return output

        calibration_stationary_filters: dict[str, CalibrationStationaryFilter] = {}

        def _docking_calibration_path(web, key: str):
            status_path, _preview_path = _docking_runtime_paths(web, key)
            return None if status_path is None else Path(status_path).parent / "seer-camera-calibration.json"

        def _default_docking_calibration_state(web, key: str):
            context = _docking_profile_context(web, key)
            mount = (context.get("effective", {}) or {}).get("camera_mount", {}) if isinstance(context.get("effective", {}), Mapping) else {}
            xyz = list(mount.get("xyz_m", (0.0, 0.0, 0.0))) if isinstance(mount, Mapping) else [0.0, 0.0, 0.0]
            rpy = list(mount.get("rpy_deg", (0.0, 0.0, 0.0))) if isinstance(mount, Mapping) else [0.0, 0.0, 0.0]
            while len(xyz) < 3:
                xyz.append(0.0)
            while len(rpy) < 3:
                rpy.append(0.0)
            return {
                "schema": 1,
                "robot": str(key),
                "robot_ip": str(context.get("robot_ip", "") or ""),
                "status": "idle",
                "step_index": 0,
                "targets_m": [float(v) for v in DEFAULT_TARGETS_M],
                "steps": [],
                "candidate": None,
                "last_quality": None,
                "saved": False,
                "started_at": None,
                "updated_at": time.time(),
                "original_mount": {
                    "xyz_m": [float(v) for v in xyz[:3]],
                    "rpy_deg": [float(v) for v in rpy[:3]],
                },
                "message": "캘리브레이션을 시작하면 첫 위치만 안내합니다.",
            }

        def _read_docking_calibration_state(web, key: str):
            path = _docking_calibration_path(web, key)
            default = _default_docking_calibration_state(web, key)
            if path is None or not path.is_file():
                return default
            try:
                state = read_json_snapshot(path, retries=2, retry_delay_s=0.001)
            except (OSError, TimeoutError, ValueError, json.JSONDecodeError):
                return default
            if not isinstance(state, dict) or str(state.get("robot", "") or "") != str(key):
                return default
            targets = state.get("targets_m")
            if not isinstance(targets, list) or len(targets) != len(DEFAULT_TARGETS_M):
                state["targets_m"] = [float(v) for v in DEFAULT_TARGETS_M]
            state.setdefault("steps", [])
            state.setdefault("step_index", len(state.get("steps", [])) if isinstance(state.get("steps"), list) else 0)
            state.setdefault("candidate", None)
            state.setdefault("last_quality", None)
            state.setdefault("saved", False)
            state.setdefault("original_mount", default["original_mount"])
            state.setdefault("status", "idle")
            state.setdefault("message", default["message"])
            return state

        def _write_docking_calibration_state(web, key: str, state: Mapping[str, object]):
            path = _docking_calibration_path(web, key)
            if path is None:
                raise ValueError("calibration runtime path unavailable")
            payload = dict(state)
            payload["schema"] = 1
            payload["robot"] = str(key)
            payload["robot_ip"] = _docking_robot_ip(web, key)
            payload["updated_at"] = time.time()
            path.parent.mkdir(parents=True, exist_ok=True)
            atomic_write_json(path, payload, timeout_s=0.30)
            return payload

        def _calibration_stationary_snapshot(state: Mapping[str, object], live: Mapping[str, object]):
            now = time.time()
            try:
                manual_until = float(state.get("manual_motion_until", 0.0) or 0.0)
            except (TypeError, ValueError):
                manual_until = 0.0
            manual_recent = manual_until > now
            robot_key = str(state.get("robot", "") or state.get("robot_ip", "") or "default")
            motion_filter = calibration_stationary_filters.get(robot_key)
            if motion_filter is None:
                motion_filter = CalibrationStationaryFilter()
                calibration_stationary_filters[robot_key] = motion_filter
            return motion_filter.update(live, manual_recent=manual_recent, now=now)

        def _calibration_frame_payload(web, key: str):
            state = _read_docking_calibration_state(web, key)
            live, preview_path = _read_camera_docking_status(web, key)
            live_status = str(live.get("status", "") or "").lower()
            live_mode = str(live.get("run_mode", "") or "").upper()
            if live_status not in {"starting", "running"} or live_mode != "PREVIEW":
                return {"ok": False, "error": "Camera PREVIEW가 실행 중이 아닙니다."}
            telemetry_path = _docking_preview_telemetry_path(preview_path)
            if telemetry_path is None or not telemetry_path.is_file():
                return {"ok": False, "error": "아직 새 카메라 frame이 없습니다."}
            try:
                frame = read_json_snapshot(telemetry_path, retries=3, retry_delay_s=0.001)
            except (OSError, ValueError, json.JSONDecodeError, TimeoutError) as exc:
                return {"ok": False, "error": f"카메라 frame telemetry 읽기 실패: {type(exc).__name__}"}
            if not isinstance(frame, dict):
                return {"ok": False, "error": "카메라 frame telemetry 형식이 올바르지 않습니다."}
            expected_session = str(live.get("session_id", "") or "")
            frame_session = str(frame.get("session_id", "") or "")
            if expected_session and frame_session != expected_session:
                return {"ok": False, "error": "이전 PREVIEW frame을 기다리지 않고 새 세션 frame을 기다리는 중입니다."}
            try:
                frame_time = float(frame.get("frame_updated_at", frame.get("updated_at", 0.0)) or 0.0)
                frame_age = max(0.0, time.time() - frame_time)
            except (TypeError, ValueError):
                frame_time = 0.0
                frame_age = float("inf")
            if not math.isfinite(frame_age) or frame_age > 1.5:
                return {"ok": False, "error": f"카메라 frame이 오래되었습니다 ({frame_age:.1f}s)."}
            stationary, stationary_reason, vx, w = _calibration_stationary_snapshot(state, frame)
            sample = {
                "tag_control_valid": bool(frame.get("tag_control_valid", False)),
                "tag_visible": bool(frame.get("tag_visible", False)),
                "tag_depth_m": frame.get("tag_depth_m"),
                "lidar_wall_distance_m": frame.get("lidar_wall_distance_m"),
                "seer_vx_mps": frame.get("seer_vx_mps"),
                "seer_w_rps": frame.get("seer_w_rps"),
                "reprojection_error_px": frame.get("reprojection_error_px"),
                "wall_plane_rms_mm": frame.get("wall_plane_rms_mm"),
                "pnp_t_camera_marker": frame.get("pnp_t_camera_marker"),
                "calibration_stationary": stationary,
            }
            try:
                step_index = int(state.get("step_index", 0) or 0)
            except (TypeError, ValueError):
                step_index = 0
            targets = state.get("targets_m", [float(v) for v in DEFAULT_TARGETS_M])
            target = targets[step_index] if isinstance(targets, list) and 0 <= step_index < len(targets) else None
            usable = False
            usable_reason = "측정 단계 완료"
            if target is not None:
                usable, usable_reason = sample_is_usable(sample, target_distance_m=float(target))
            return {
                "ok": True,
                "frame_id": f"{frame.get('preview_seq', '')}:{frame_time:.6f}",
                "preview_seq": frame.get("preview_seq"),
                "frame_updated_at": frame_time,
                "frame_age_ms": round(frame_age * 1000.0, 1),
                "stationary": stationary,
                "stationary_reason": stationary_reason,
                "seer_vx_mps": vx if math.isfinite(vx) else None,
                "seer_w_rps": w if math.isfinite(w) else None,
                "target_distance_m": target,
                "usable": bool(usable),
                "usable_reason": str(usable_reason),
                "sample": sample,
            }

        def _calibration_status_payload(web, key: str):
            state = _read_docking_calibration_state(web, key)
            live, _preview_path = _read_camera_docking_status(web, key)
            current = {
                "status": str(live.get("status", "idle") or "idle"),
                "run_mode": str(live.get("run_mode", "-") or "-"),
                "phase": str(live.get("phase", "IDLE") or "IDLE"),
                "tag_control_valid": bool(live.get("tag_control_valid", False)),
                "tag_visible": bool(live.get("tag_visible", False)),
                "tag_depth_m": live.get("tag_depth_m"),
                "lidar_wall_distance_m": live.get("lidar_wall_distance_m"),
                "seer_vx_mps": live.get("seer_vx_mps"),
                "seer_w_rps": live.get("seer_w_rps"),
                "reprojection_error_px": live.get("reprojection_error_px"),
                "wall_plane_rms_mm": live.get("wall_plane_rms_mm"),
                "pnp_t_camera_marker": live.get("pnp_t_camera_marker"),
                "camera_mount_x_m": live.get("camera_mount_x_m"),
                "camera_mount_y_m": live.get("camera_mount_y_m"),
                "camera_mount_z_m": live.get("camera_mount_z_m"),
                "camera_mount_roll_deg": live.get("camera_mount_roll_deg"),
                "camera_mount_pitch_deg": live.get("camera_mount_pitch_deg"),
                "camera_mount_yaw_deg": live.get("camera_mount_yaw_deg"),
            }
            try:
                step_index = int(state.get("step_index", 0) or 0)
            except (TypeError, ValueError):
                step_index = 0
            targets = state.get("targets_m", [float(v) for v in DEFAULT_TARGETS_M])
            target = targets[step_index] if isinstance(targets, list) and 0 <= step_index < len(targets) else None
            current["target_distance_m"] = target
            try:
                wall = float(current.get("lidar_wall_distance_m"))
                current["distance_error_m"] = None if target is None else round(wall - float(target), 4)
            except (TypeError, ValueError):
                current["distance_error_m"] = None
            stationary, stationary_reason, vx, w = _calibration_stationary_snapshot(state, live)
            current["stationary"] = stationary
            current["stationary_reason"] = stationary_reason
            current["seer_vx_mps"] = None if not math.isfinite(vx) else vx
            current["seer_w_rps"] = None if not math.isfinite(w) else w
            return {"ok": True, "state": state, "current": current}

        def _calibration_backup_payload(web, key: str):
            """Return a password-free, per-AMR calibration/model backup.

            The exact uploaded ``.model`` bytes are embedded as base64url when
            this AMR has an IP-local model file. Camera XYZ/RPY and the full
            normalized robot-model fields are always included as readable JSON
            metadata. The WebUI password is never part of the payload.
            """

            context = _docking_profile_context(web, key)
            effective = context.get("effective", {}) if isinstance(context, Mapping) else {}
            if not isinstance(effective, Mapping):
                effective = {}
            robot_ip = str(context.get("robot_ip", "") or "").strip()
            mount = effective.get("camera_mount", {})
            camera = effective.get("camera", {})
            model = effective.get("robot_model", {})
            if not isinstance(mount, Mapping):
                mount = {}
            if not isinstance(camera, Mapping):
                camera = {}
            if not isinstance(model, Mapping):
                model = {}
            xyz = list(mount.get("xyz_m", (0.0, 0.0, 0.0)))
            rpy = list(mount.get("rpy_deg", (0.0, 0.0, 0.0)))
            while len(xyz) < 3:
                xyz.append(0.0)
            while len(rpy) < 3:
                rpy.append(0.0)

            model_payload = dict(model)
            model_file = {
                "embedded": False,
                "name": str(model.get("model_file_name", "") or ""),
                "sha256": str(model.get("model_file_sha256", "") or ""),
                "size_bytes": int(model.get("model_file_size_bytes", 0) or 0),
                "encoding": "base64url",
                "data_b64url": "",
            }
            model_path = context.get("model_path") if isinstance(context, Mapping) else None
            expected_sha = str(model.get("model_file_sha256", "") or "").strip().lower()
            if model_path is not None and Path(model_path).is_file():
                raw_model = Path(model_path).read_bytes()
                if not raw_model or len(raw_model) > MAX_MODEL_FILE_BYTES:
                    raise ValueError("저장된 .model 파일 크기가 유효하지 않아 백업할 수 없습니다.")
                original_name = str(model.get("model_file_name", "") or Path(model_path).name)
                parsed_model = parse_seer_model_bytes(raw_model, source_name=original_name)
                actual_sha = hashlib.sha256(raw_model).hexdigest()
                if expected_sha and actual_sha != expected_sha:
                    raise ValueError("저장된 .model 파일 SHA-256이 프로파일과 달라 백업을 중단했습니다.")
                model_payload.update(parsed_model)
                model_file = {
                    "embedded": True,
                    "name": str(parsed_model.get("model_file_name", original_name) or original_name),
                    "sha256": actual_sha,
                    "size_bytes": len(raw_model),
                    "encoding": "base64url",
                    "data_b64url": base64.urlsafe_b64encode(raw_model).decode("ascii").rstrip("="),
                }
            elif expected_sha:
                raise ValueError("프로파일에는 .model이 등록되어 있지만 원본 모델 파일을 찾을 수 없어 백업을 중단했습니다.")

            state = _read_docking_calibration_state(web, key)
            return {
                "schema": 2,
                "kind": "seer-camera-calibration-backup",
                "robot": str(key),
                "robot_ip": robot_ip,
                "created_at": time.time(),
                "camera": {
                    "serial": str(camera.get("serial", "") or ""),
                    "rotation_deg": int(camera.get("rotation_deg", 0) or 0),
                },
                "robot_model": model_payload,
                "model_file": model_file,
                "camera_mount": {
                    "xyz_m": [float(v) for v in xyz[:3]],
                    "rpy_deg": [float(v) for v in rpy[:3]],
                },
                "calibration_state": state,
            }

        def _docking_preview_telemetry_path(preview_path):
            if preview_path is None:
                return None
            preview_path = Path(preview_path)
            return preview_path.with_name(preview_path.stem + "-telemetry.json")

        def _docking_recordings_root(web, key: str):
            status_path, _preview_path = _docking_runtime_paths(web, key)
            return None if status_path is None else Path(status_path).parent / "seer-docking-recordings"

        def _safe_docking_recording_dir(web, key: str, session_name: str):
            root = _docking_recordings_root(web, key)
            session_name = str(session_name or "").strip()
            if root is None or not session_name or session_name in {".", ".."}:
                return None
            if Path(session_name).name != session_name or any(ch not in "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-" for ch in session_name):
                return None
            parents = [root]
            if len(session_name) > 8 and session_name[8] == '-':
                day = f'{session_name[:4]}-{session_name[4:6]}-{session_name[6:8]}'
                try:
                    parents.insert(0, root / date.fromisoformat(day).isoformat())
                except ValueError:
                    pass
            try:
                resolved_root = root.resolve()
            except (OSError, RuntimeError):
                return None
            for parent in parents:
                try:
                    candidate = parent / session_name
                    resolved_parent = parent.resolve()
                    if parent != root and resolved_parent.parent != resolved_root:
                        continue
                    if candidate.is_dir() and candidate.resolve().parent == resolved_parent:
                        return candidate
                except (OSError, RuntimeError):
                    continue
            return None

        def _docking_recording_entries(web, key: str, limit: int = 12):
            root = _docking_recordings_root(web, key)
            if root is None or not root.is_dir():
                return []
            entries = []
            limit = max(1, int(limit))
            try:
                days, sessions = [], {}
                resolved_root = root.resolve()
                for item in root.iterdir():
                    if not item.is_dir() or item.resolve().parent != resolved_root:
                        continue
                    if len(item.name) == 10 and item.name[4] == '-' and item.name[7] == '-':
                        days.append(item)
                    else:
                        sessions[item.name] = item
                dated_count = 0
                for day in sorted(days, reverse=True):
                    resolved_day = day.resolve()
                    for item in day.iterdir():
                        if item.is_dir() and item.resolve().parent == resolved_day:
                            sessions[item.name] = item
                            dated_count += 1
                    if dated_count >= limit:
                        break
            except (OSError, RuntimeError):
                return []
            for name in sorted(sessions, reverse=True)[:limit]:
                folder = sessions[name]
                meta_path = folder / "session.json"
                try:
                    meta = read_json_snapshot(meta_path, retries=2, retry_delay_s=0.001) if meta_path.is_file() else {}
                except (OSError, TimeoutError, ValueError, json.JSONDecodeError):
                    meta = {}
                if not isinstance(meta, dict):
                    meta = {}
                video_path = folder / str(meta.get("video_file", "camera_commands.avi") or "camera_commands.avi")
                csv_path = folder / str(meta.get("telemetry_file", "telemetry.csv") or "telemetry.csv")
                try:
                    video_size = video_path.stat().st_size if video_path.is_file() else 0
                    csv_size = csv_path.stat().st_size if csv_path.is_file() else 0
                except OSError:
                    continue
                entries.append({
                    "session": folder.name,
                    "meta": meta,
                    "video_exists": video_size > 0,
                    "video_size": video_size,
                    "csv_exists": csv_size > 0,
                    "csv_size": csv_size,
                    "final_pose_exists": (folder / 'final_pose.csv').is_file(),
                })
            return entries

        def _docking_human_bytes(value):
            try:
                size = float(value or 0)
            except (TypeError, ValueError):
                return "-"
            units = ["B", "KB", "MB", "GB"]
            for unit in units:
                if size < 1024.0 or unit == units[-1]:
                    return f"{size:.0f} {unit}" if unit == "B" else f"{size:.1f} {unit}"
                size /= 1024.0
            return "-"

        def _read_camera_docking_status(web, key: str):
            status_path, preview_path = _docking_runtime_paths(web, key)
            idle = {
                "schema": 1,
                "status": "idle",
                "phase": "IDLE",
                "message": "아직 Camera Docking Action을 실행하지 않았습니다.",
                "age_sec": None,
            }
            if status_path is None:
                return _decorate_docking_profile_status(web, key, idle), preview_path
            try:
                payload = read_json_snapshot(status_path, retries=3, retry_delay_s=0.001)
            except (OSError, ValueError, json.JSONDecodeError, TimeoutError):
                return _decorate_docking_profile_status(web, key, idle), preview_path
            if not isinstance(payload, dict):
                return _decorate_docking_profile_status(web, key, idle), preview_path
            payload = dict(payload)

            # The JPEG worker writes telemetry beside the exact frame it
            # publishes.  Merge it only when it belongs to the same camera
            # session.  This makes the table follow the actual RGB-D frame even
            # if the high-rate action-status mailbox briefly loses a Windows
            # file-lock race.  It also prevents an old JPEG from a previous run
            # from being displayed as current.
            telemetry_path = _docking_preview_telemetry_path(preview_path)
            if telemetry_path is not None:
                startup_phase = str(payload.get("phase", "") or "").upper()
                lifecycle_status = str(payload.get("status", "") or "").lower()
                waiting_for_first_frame = (
                    lifecycle_status in {"starting", "running"}
                    and startup_phase in {
                        "CAMERA_PROBE",
                        "CAMERA_OPEN",
                        "CAMERA_READY",
                        "LIVE_PREFLIGHT",
                        "LIVE_READY",
                        "CAMERA_STREAMING",
                    }
                    and not telemetry_path.is_file()
                )
                if waiting_for_first_frame:
                    frame_status = {}
                    payload["telemetry_read_error"] = "Waiting for first camera frame"
                elif not telemetry_path.is_file() and startup_phase == "CAMERA_OPEN_FAILED":
                    frame_status = {}
                    payload["telemetry_read_error"] = "No camera frame produced; see CAMERA_OPEN_FAILED message"
                else:
                    try:
                        frame_status = read_json_snapshot(telemetry_path, retries=3, retry_delay_s=0.001)
                        payload["telemetry_read_error"] = ""
                    except (OSError, ValueError, json.JSONDecodeError, TimeoutError) as exc:
                        frame_status = {}
                        payload["telemetry_read_error"] = f"{type(exc).__name__}: {exc}"
                expected_session = str(payload.get("session_id", "") or "")
                frame_session = str(frame_status.get("session_id", "") or "") if isinstance(frame_status, dict) else ""
                frame_mode = frame_status.get("marker_target_mode") if isinstance(frame_status, Mapping) else None
                target_switch_pending = bool(frame_mode is not None and frame_mode != payload.get("marker_target_mode"))
                if payload.get("run_mode") == "PREVIEW" and frame_session == expected_session and frame_session:
                    target_switch_pending |= (
                        frame_status.get("preview_selection_revision") != payload.get("preview_selection_revision")
                    )
                payload["preview_target_switch_pending"] = target_switch_pending
                if target_switch_pending:
                    payload["marker_target_frame_valid"] = False
                    payload["marker_target_capture"] = None
                if expected_session and frame_session == expected_session and not target_switch_pending:
                    try:
                        frame_age = max(0.0, time.time() - float(frame_status.get("frame_updated_at", frame_status.get("updated_at", 0.0)) or 0.0))
                    except (TypeError, ValueError):
                        frame_age = float("inf")
                    if frame_age <= 3.0:
                        # Lifecycle fields may advance to RUNNING/CENTERLINE_*
                        # from the frame producer.  Keep identity fields from the
                        # action status and merge the actual frame/control values.
                        for field, value in frame_status.items():
                            # A late camera frame must not overwrite the terminal
                            # DOCKED/FAILED lifecycle reported by the Action.
                            protected = {"action_id", "robot_ip", "started_at", "session_id"}
                            if lifecycle_status in {"finished", "failed", "stopped", "stale"}:
                                protected.update({"status", "phase", "message", "updated_at", "run_mode"})
                            if field not in protected:
                                payload[field] = value
                        payload["frame_age_sec"] = frame_age
                        payload["telemetry_source"] = "preview-frame"

            try:
                age = max(0.0, time.time() - float(payload.get("updated_at", 0.0) or 0.0))
            except (TypeError, ValueError):
                age = None
            payload["age_sec"] = age
            if payload.get("status") in {"starting", "running"} and age is not None and age > 5.0:
                payload.update(
                    status="stale",
                    phase="STALE",
                    message="Camera Docking heartbeat가 5초 이상 갱신되지 않았습니다.",
                )
            return _decorate_docking_profile_status(web, key, payload), preview_path

        def _docking_value(value, *, digits=3, suffix=""):
            if value is None or value == "":
                return "-"
            try:
                return f"{float(value):.{digits}f}{suffix}"
            except (TypeError, ValueError):
                return str(value)

        marker_target_labels = {
            "marker": "2번 · 완전 삽입 위치",
            "marker_charge_creep": "3번 · 핀 삽입 직전",
            "marker_pin_insert": "4번 · 핀 삽입 보정",
            "marker_two_stage": "5번 · 1차 핀 진입 전",
            "marker_two_stage_final": "5번 · 2차 완전 삽입",
            "marker_reapproach": "6번 · 완전 삽입/1회 복귀",
        }

        def _saved_marker_text(mode, target, path):
            return (f"{marker_target_labels[mode]}: 저장됨 · X={float(target['x_m'])*1000:.2f}mm · "
                    f"Y(참고)={float(target['y_m'])*1000:.2f}mm · Z={float(target['z_m'])*1000:.2f}mm · "
                    f"yaw={float(target['yaw_deg']):.3f}° · tag ID={target['tag_id']} · {path.parent.name}")

        def _render_seer_camera_docking_page(web, query):
            specs = [
                spec for spec in web._specs.values()
                if getattr(spec, "manufacturer", "") == "seer"
            ]
            if not specs:
                return render.page(
                    "Camera Docking",
                    '<div class="section"><h2>Camera Docking</h2><p>SEER AMR이 없습니다.</p></div>',
                    current="/camera",
                )
            selected_key = str((query or {}).get("robot", "") or "").strip()
            spec = next((item for item in specs if item.key == selected_key), specs[0])
            key = str(spec.key)
            status, preview_path = _read_camera_docking_status(web, key)
            status_text = str(status.get("status", "idle") or "idle")
            phase = str(status.get("phase", "IDLE") or "IDLE")
            message = str(status.get("message", "") or "")
            run_mode = str(status.get("run_mode", "-") or "-")
            age = status.get("age_sec")
            age_text = "-" if age is None else f"{float(age):.1f}s"
            active = status_text in {"starting", "running"}
            pill_class = "success" if status_text == "finished" else ("danger" if status_text in {"failed", "stale"} else "")

            options = "".join(
                f'<option value="{render.esc(item.key)}"{" selected" if item.key == key else ""}>'
                f'{render.esc(_seer_nickname_ip_label(item))}</option>'
                for item in specs
            )
            selector = (
                '<form method="get" action="/camera" style="display:flex;gap:8px;align-items:center;flex-wrap:wrap">'
                '<label>AMR <select name="robot">' + options + '</select></label>'
                '<input type="hidden" name="refresh" value="1">'
                '<button class="btn" type="submit">선택</button></form>'
            )

            robot_q = urllib.parse.quote(key, safe=":")
            stream_stamp = int(time.time() * 1000)
            preview_html = (
                '<div style="display:grid;gap:8px">'
                '<div style="display:flex;gap:8px;align-items:center;flex-wrap:wrap">'
                '<span class="status success"><span class="dot success"></span>실시간 RGB + Depth</span>'
                '<span class="muted">Standalone camera-only와 동일한 filtered tracker · RGB + Depth · 목표 30 FPS</span>'
                '</div>'
                f'<img id="seer-docking-live-preview" src="/seer/docking/stream.mjpg?robot={robot_q}&v={stream_stamp}" '
                'alt="RealSense live RGB plus depth filtered AprilTag docking stream" '
                'style="display:block;width:100%;max-width:1800px;height:auto;object-fit:contain;background:#111;border:1px solid var(--border);border-radius:12px">'
                '<div id="dock-preview-reference" class="muted" hidden></div>'
                '<div id="dock-camera-completion" role="status" aria-live="polite" style="display:none;margin-top:7px;padding:8px 10px;border-radius:7px;font-weight:700;background:#0c3b20;color:#d9ffe9"></div>'
                '<p id="dock-charge-diagnostics" role="status" aria-live="polite" style="white-space:pre-wrap;overflow-wrap:anywhere"></p>'
                '<div style="font-size:12px;margin-top:4px">정답 marker PnP: <strong id="dock-marker-pnp-readout">-</strong></div>'
                '<small class="muted">기존 camera-only 창과 같은 corner median/EMA, pitch filter, IPPE 후보 안정화 결과를 왼쪽 RGB에 표시하고 오른쪽에는 RealSense depth colormap을 실시간으로 표시합니다.</small>'
                '</div>'
            )

            csrf = render.esc(web._csrf)
            return_to = f"/camera?robot={urllib.parse.quote(key, safe=':')}&refresh=1"

            profile_context = _docking_profile_context(web, key)
            editable_profile = profile_context.get("editable", {})
            profile_model = editable_profile.get("robot_model", {}) if isinstance(editable_profile, Mapping) else {}
            profile_camera = editable_profile.get("camera", {}) if isinstance(editable_profile, Mapping) else {}
            profile_mount = editable_profile.get("camera_mount", {}) if isinstance(editable_profile, Mapping) else {}
            profile_limits = editable_profile.get("docking_limits", {}) if isinstance(editable_profile, Mapping) else {}
            profile_final_base_wall_distance_m = (profile_limits.get("final_base_wall_distance_m", 0.72) if isinstance(profile_limits, Mapping) else 0.72)
            profile_entry_gate_enabled = bool(profile_limits.get("straight_only_entry_gate_enabled", True) if isinstance(profile_limits, Mapping) else True)
            profile_entry_gate_wall_distance_m = (profile_limits.get("straight_only_entry_wall_distance_m", 1.20) if isinstance(profile_limits, Mapping) else 1.20)
            profile_xyz = list(profile_mount.get("xyz_m", (0.0, 0.0, 0.0))) if isinstance(profile_mount, Mapping) else [0.0, 0.0, 0.0]
            profile_rpy = list(profile_mount.get("rpy_deg", (0.0, 0.0, 0.0))) if isinstance(profile_mount, Mapping) else [0.0, 0.0, 0.0]
            try:
                profile_camera_rotation_deg = int(profile_camera.get("rotation_deg", 0) or 0) if isinstance(profile_camera, Mapping) else 0
            except (TypeError, ValueError):
                profile_camera_rotation_deg = 0
            if profile_camera_rotation_deg not in {0, 90, 180, 270}:
                profile_camera_rotation_deg = 0
            while len(profile_xyz) < 3:
                profile_xyz.append(0.0)
            while len(profile_rpy) < 3:
                profile_rpy.append(0.0)
            profile_saved = bool(profile_context.get("profile"))
            profile_error = str(profile_context.get("error", "") or "")
            profile_source_text = "IP별 저장 프로파일" if profile_saved else "기본 docking.json (아직 IP별 저장 없음)"
            profile_error_html = (
                f'<p class="error-notice">프로파일 읽기 오류: {render.esc(profile_error)}</p>'
                if profile_error else ""
            )
            save_disabled = " disabled" if active else ""
            profile_model_file_name = str(profile_model.get("model_file_name", "") or "") if isinstance(profile_model, Mapping) else ""
            profile_model_file_sha = str(profile_model.get("model_file_sha256", "") or "") if isinstance(profile_model, Mapping) else ""
            try:
                profile_model_file_size = int(profile_model.get("model_file_size_bytes", 0) or 0) if isinstance(profile_model, Mapping) else 0
            except (TypeError, ValueError):
                profile_model_file_size = 0
            uploaded_model_locked = bool(profile_model_file_sha)
            model_readonly = " readonly" if uploaded_model_locked else ""
            saved_model_file_html = (
                '<div style="padding:10px 12px;border:1px solid var(--border);border-radius:10px;background:var(--panel-2,rgba(255,255,255,.025))">'
                f'<strong>현재 저장된 .model</strong><div class="muted" style="margin-top:5px">{render.esc(profile_model_file_name)} · {profile_model_file_size:,} bytes · SHA-256 <code>{render.esc(profile_model_file_sha[:16])}…</code></div>'
                '<small class="muted">이 파일이 도킹 시작 때 다시 SHA-256 검증/파싱되며 모델 geometry의 source of truth로 사용됩니다. 카메라 오프셋만 별도로 수정할 수 있습니다.</small></div>'
                if uploaded_model_locked else
                '<div class="muted">아직 이 IP에 저장된 .model 파일이 없습니다. 파일을 선택하면 브라우저에서 먼저 파싱/미리보기하고, 저장 시 서버가 다시 검증합니다.</div>'
            )
            profile_form = (
                '<div class="card" style="margin-top:12px"><div style="display:flex;justify-content:space-between;gap:10px;align-items:center;flex-wrap:wrap">'
                '<div><h3 style="margin:0">AMR별 모델 / 카메라 / 최종 접근거리 설정</h3>'
                '<p class="muted" style="margin:5px 0 0">고급 설정입니다. 선택한 AMR IP에만 적용됩니다. .model, Camera serial, XYZ/RPY와 회전중심→벽 최종 접근거리를 저장하며 저장 시 WebUI 로그인 비밀번호를 다시 입력해야 합니다.</p></div>'
                f'<span class="status {"success" if profile_saved else ""}"><span class="dot {"success" if profile_saved else ""}"></span>{render.esc(profile_source_text)}</span></div>'
                f'{profile_error_html}'
                '<form id="seer-docking-profile-form" method="post" action="/seer/docking/profile" style="display:grid;gap:12px;margin-top:12px">'
                f'<input type="hidden" name="csrf_token" value="{csrf}">'
                f'<input type="hidden" name="robot" value="{render.esc(key)}">'
                '<div style="display:grid;grid-template-columns:repeat(auto-fit,minmax(220px,1fr));gap:10px;align-items:end">'
                f'<label>AMR IP<input type="text" value="{render.esc(str(profile_context.get("robot_ip", "") or ""))}" readonly></label>'
                '<label>SEER 모델 파일 (.model)<input id="seer-docking-model-file" type="file" accept=".model"></label>'
                f'<label>Camera serial<input name="camera_serial" value="{render.esc(str(profile_camera.get("serial", "") or ""))}" maxlength="128" placeholder="비우면 기존 자동 선택"></label>'
                '<label>카메라 회전 (RGB·Depth·마커 인식)<select name="camera_rotation_deg">'
                + ''.join(f'<option value="{deg}"{" selected" if profile_camera_rotation_deg == deg else ""}>{deg}°</option>' for deg in (0, 90, 180, 270))
                + '</select></label>'
                '</div>'
                '<small class="muted">카메라가 거꾸로 장착되었으면 180°를 선택하고 이 AMR의 설정을 저장하세요. RGB 표시와 Depth 영상, ArUco/AprilTag 검출 및 좌표 계산에 동시에 적용됩니다. 마커 정답 JSON은 변경 전 회전값과 호환되지 않으므로 PREVIEW에서 다시 저장해야 합니다. Camera Roll을 영상 보정 목적으로 추가로 180° 변경하지 마세요.</small>'
                f'{saved_model_file_html}'
                '<div id="seer-docking-model-file-status" class="muted">파일을 새로 선택하면 현재 모델을 교체합니다. 선택만으로는 서버 설정이 바뀌지 않습니다.</div>'
                '<div style="display:grid;grid-template-columns:minmax(300px,1fr) minmax(260px,420px);gap:14px;align-items:start">'
                '<div style="display:grid;gap:10px">'
                '<strong>AMR 모델 geometry · .model 자동 파싱값</strong>'
                '<div style="display:grid;grid-template-columns:repeat(auto-fit,minmax(145px,1fr));gap:10px">'
                f'<label>모델명<input name="model_name" value="{render.esc(str(profile_model.get("name", "") or ""))}" required maxlength="128"{model_readonly}></label>'
                f'<label>모델 데이터 출처<input name="geometry_source" value="{render.esc(str(profile_model.get("geometry_source", "") or ""))}" maxlength="256"{model_readonly}></label>'
                f'<label>Front from RC (m)<input type="number" name="chassis_head_m" value="{render.esc(str(profile_model.get("chassis_head_m", 0.4791)))}" min="0.05" max="5" step="0.0001" required{model_readonly}></label>'
                f'<label>Rear from RC (m)<input type="number" name="chassis_tail_m" value="{render.esc(str(profile_model.get("chassis_tail_m", 0.4791)))}" min="0.05" max="5" step="0.0001" required{model_readonly}></label>'
                f'<label>Width (m)<input type="number" name="chassis_width_m" value="{render.esc(str(profile_model.get("chassis_width_m", 0.593)))}" min="0.05" max="5" step="0.0001" required{model_readonly}></label>'
                f'<label>회전중심 X · shape frame (m)<input type="number" name="rotation_center_x_m" value="{render.esc(str(profile_model.get("rotation_center_x_m", 0.0)))}" min="-5" max="5" step="0.0001" required{model_readonly}></label>'
                f'<label>회전중심 Y · shape frame (m)<input type="number" name="rotation_center_y_m" value="{render.esc(str(profile_model.get("rotation_center_y_m", 0.0)))}" min="-5" max="5" step="0.0001" required{model_readonly}></label>'
                f'<label>Wheel radius (m)<input type="number" name="wheel_radius_m" value="{render.esc(str(profile_model.get("wheel_radius_m", 0.075)))}" min="0.01" max="1" step="0.0001" required{model_readonly}></label>'
                f'<label>Track width (m)<input type="number" name="track_width_m" value="{render.esc(str(profile_model.get("track_width_m", 0.469)))}" min="0.05" max="5" step="0.0001" required{model_readonly}></label>'
                f'<label>Reduction ratio<input type="number" name="reduction_ratio" value="{render.esc(str(profile_model.get("reduction_ratio", 15.0)))}" min="0.1" max="500" step="0.001" required{model_readonly}></label>'
                f'<label>Motor max RPM<input type="number" name="motor_max_rpm" value="{render.esc(str(profile_model.get("motor_max_rpm", 3000)))}" min="1" max="100000" step="1" required{model_readonly}></label>'
                '</div></div>'
                '<div style="display:grid;gap:8px"><strong>모델 / 회전중심 미리보기</strong>'
                '<canvas id="seer-docking-model-preview" width="620" height="360" style="width:100%;height:auto;min-height:250px;border:1px solid var(--border);border-radius:10px;background:#111820"></canvas>'
                '<small class="muted">파란 사각형은 차체, 청록 십자는 실제 회전중심/SEER base origin, 주황 점은 카메라 optical centre입니다.</small></div>'
                '</div>'
                '<strong>도킹 거리 설정 · AMR 회전중심 → 벽</strong>'
                '<div style="display:grid;grid-template-columns:repeat(auto-fit,minmax(240px,1fr));gap:10px;align-items:end">'
                f'<label>최종 정지 거리 (m)<input type="number" name="final_base_wall_distance_m" value="{render.esc(str(profile_final_base_wall_distance_m))}" min="0.20" max="3.0" step="0.001" required></label>'
                '<label>ENTRY GATE 사용<select name="straight_only_entry_gate_enabled">'
                f'<option value="true"{" selected" if profile_entry_gate_enabled else ""}>사용</option>'
                f'<option value="false"{" selected" if not profile_entry_gate_enabled else ""}>미사용</option>'
                '</select></label>'
                f'<label>ENTRY GATE 거리 (m)<input type="number" name="straight_only_entry_wall_distance_m" value="{render.esc(str(profile_entry_gate_wall_distance_m))}" min="0.25" max="5.0" step="0.01" required></label>'
                '</div>'
                '<small class="muted">사용 시 ENTRY GATE는 “이 거리에서 정렬 시작”이 아니라 “이 거리까지 정렬 완료” 기준입니다. 시스템은 게이트 바깥쪽에서 미리 Camera X + Yaw를 맞추고, 게이트를 통과할 때 STRAIGHT LOCK 후 도킹 끝까지 w=0 직진만 합니다. 미사용 시 게이트 정지/직진 잠금을 적용하지 않고 Camera X + Yaw 연속 접근을 사용합니다.</small>'
                '<strong>카메라 오프셋 · 실제 회전중심 → camera optical centre</strong>'
                '<div style="display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:10px">'
                f'<label>X (m)<input type="number" name="camera_x_m" value="{render.esc(str(profile_xyz[0]))}" min="-5" max="5" step="0.0001" required></label>'
                f'<label>Y (m)<input type="number" name="camera_y_m" value="{render.esc(str(profile_xyz[1]))}" min="-5" max="5" step="0.0001" required></label>'
                f'<label>Z (m)<input type="number" name="camera_z_m" value="{render.esc(str(profile_xyz[2]))}" min="-5" max="5" step="0.0001" required></label>'
                f'<label>Roll (°)<input type="number" name="camera_roll_deg" value="{render.esc(str(profile_rpy[0]))}" min="-180" max="180" step="0.01" required></label>'
                f'<label>Pitch (°)<input type="number" name="camera_pitch_deg" value="{render.esc(str(profile_rpy[1]))}" min="-180" max="180" step="0.01" required></label>'
                f'<label>Yaw (°)<input type="number" name="camera_yaw_deg" value="{render.esc(str(profile_rpy[2]))}" min="-180" max="180" step="0.01" required></label>'
                '</div>'
                '<div style="display:grid;grid-template-columns:minmax(220px,420px) auto;gap:10px;align-items:end">'
                '<label>WebUI 로그인 비밀번호 재입력<input type="password" name="reauth_password" autocomplete="current-password" required></label>'
                f'<button id="seer-docking-profile-save" class="btn danger" type="submit"{save_disabled}>이 AMR IP 고급 도킹 설정 저장</button>'
                '</div>'
                '<small class="muted">새 .model을 선택한 경우 원본 파일을 IP별 runtime에 저장하고 서버가 다시 파싱합니다. 회전중심→벽 최종 접근거리도 같은 IP별 프로파일에 저장되어 다음 PREVIEW/LIVE부터 적용됩니다. 비밀번호는 파일/프로파일에 저장되지 않습니다.</small>'
                '</form></div>'
            )
            profile_upload_script = (
                '<script>(function(){'
                f'var MAX_MODEL_BYTES={MAX_MODEL_FILE_BYTES},CHUNK_BYTES={MODEL_UPLOAD_CHUNK_BYTES};'
                f'var CSRF={json.dumps(str(web._csrf))},ROBOT={json.dumps(str(key))},RETURN_TO={json.dumps(return_to)};'
                'var form=document.getElementById("seer-docking-profile-form"),fileInput=document.getElementById("seer-docking-model-file"),statusEl=document.getElementById("seer-docking-model-file-status"),canvas=document.getElementById("seer-docking-model-preview"),saveBtn=document.getElementById("seer-docking-profile-save");if(!form||!fileInput||!canvas)return;'
                'function pval(p){if(!p||typeof p!=="object")throw new Error("model parameter missing");for(var i=0,k=["doubleValue","uint32Value","int32Value","stringValue","boolValue"];i<k.length;i++)if(Object.prototype.hasOwnProperty.call(p,k[i]))return p[k[i]];throw new Error("model parameter has no value");}'
                'function pmap(a){var o={};if(Array.isArray(a))a.forEach(function(p){if(p&&p.key)o[String(p.key)]=p;});return o;}'
                'function dp(d,k){var a=(d&&Array.isArray(d.deviceParams))?d.deviceParams:[],x=a.find(function(v){return v&&String(v.key||"")===k;});if(!x)throw new Error("missing device parameter: "+k);return x;}'
                'function arr(d,k){var x=dp(d,k),a=x.arrayParam&&x.arrayParam.params;if(!Array.isArray(a))throw new Error(k+" is not arrayParam");return pmap(a);}'
                'function combo(d,k){var x=dp(d,k),c=x.comboParam||{},ck=String(c.childKey||""),children=Array.isArray(c.childParams)?c.childParams:[],ch=children.find(function(v){return v&&String(v.key||"")===ck;});if(!ch)throw new Error("missing active combo "+k+":"+ck);return [ck,pmap(ch.params||[])];}'
                'function dtype(root,n){var a=Array.isArray(root.deviceTypes)?root.deviceTypes:[],x=a.find(function(v){return v&&String(v.name||"").toLowerCase()===n.toLowerCase();});if(!x)throw new Error("missing device type: "+n);return x;}'
                'function enabled(t){var a=Array.isArray(t.devices)?t.devices.filter(function(d){return d&&d.isEnabled===true;}):[];return a.length?a:(Array.isArray(t.devices)?t.devices.filter(Boolean):[]);}'
                'function same(a,name){if(!a.length)throw new Error("missing "+name);var v=Number(a[0]);for(var i=1;i<a.length;i++)if(Math.abs(Number(a[i])-v)>Math.max(1e-9,Math.abs(v)*1e-6))throw new Error("inconsistent "+name);return v;}'
                'function parseModel(root,fileName){if(!root||typeof root!=="object"||Array.isArray(root))throw new Error(".model root must be object");var model=String(root.model||"").trim();if(!model)throw new Error("model name missing");var cd=enabled(dtype(root,"chassis"))[0];if(!cd)throw new Error("chassis device missing");var cm=combo(cd,"mode");if(String(cm[0]).toLowerCase()!=="differential")throw new Error("자동 적용은 differential chassis만 지원합니다");var b=arr(cd,"basic"),sk=["shape2chassis_x","shape2chassis_y","shape2chassis_theta"],sp=sk.map(function(k){return Object.prototype.hasOwnProperty.call(b,k);}),tx,ty,tt;if(!sp[0]&&!sp[1]&&!sp[2]){tx=0;ty=0;tt=0;}else if(sp[0]&&sp[1]&&sp[2]){tx=Number(pval(b.shape2chassis_x));ty=Number(pval(b.shape2chassis_y));tt=Number(pval(b.shape2chassis_theta));}else{throw new Error("shape2chassis는 3개가 모두 있거나 모두 없어야 합니다");}if(!Number.isFinite(tx)||!Number.isFinite(ty)||!Number.isFinite(tt))throw new Error("shape2chassis invalid");if(Math.abs(tt)>1e-6)throw new Error("자동 적용은 shape2chassis_theta=0° 모델만 지원합니다");var sh=combo(cd,"shape");if(String(sh[0]).toLowerCase()!=="rectangle")throw new Error("자동 적용은 rectangle chassis만 지원합니다");var width=Number(pval(sh[1].width)),head=Number(pval(sh[1].head)),tail=Number(pval(sh[1].tail)),rcx=-tx,rcy=-ty,front=head-rcx,rear=tail+rcx;var ms=[];enabled(dtype(root,"motor")).forEach(function(m){try{var f=combo(m,"func");if(String(f[0]).toLowerCase()!=="walk")return;var mb=arr(m,"basic");ms.push({y:Number(pval(mb.y)),rpm:Number(pval(mb.maxRPM)),radius:Number(pval(f[1].wheelRadius)),ratio:Number(pval(f[1].reductionRatio))});}catch(_e){}});if(ms.length<2)throw new Error("enabled walk motor가 2개 이상 필요합니다");var ys=ms.map(function(m){return m.y;}),track=Math.max.apply(null,ys)-Math.min.apply(null,ys),radius=same(ms.map(function(m){return m.radius;}),"wheelRadius"),ratio=same(ms.map(function(m){return m.ratio;}),"reductionRatio"),rpm=same(ms.map(function(m){return m.rpm;}),"maxRPM");[width,front,rear,track,radius,ratio,rpm].forEach(function(v){if(!Number.isFinite(v)||v<=0)throw new Error("모델 geometry/drive 값이 유효하지 않습니다");});return {model_name:model,geometry_source:"uploaded:"+fileName,chassis_head_m:front,chassis_tail_m:rear,chassis_width_m:width,rotation_center_x_m:rcx,rotation_center_y_m:rcy,wheel_radius_m:radius,track_width_m:track,reduction_ratio:ratio,motor_max_rpm:Math.round(rpm),shape2chassis_x_m:tx,shape2chassis_y_m:ty};}'
                'function setv(n,v){var e=form.elements[n];if(e)e.value=(typeof v==="number"?String(Math.round(v*1000000)/1000000):String(v));}'
                'function apply(v){Object.keys(v).forEach(function(k){setv(k,v[k]);});draw();}'
                'function num(n,d){var e=form.elements[n],v=e?Number(e.value):NaN;return Number.isFinite(v)?v:d;}'
                'function draw(){var c=canvas.getContext("2d"),W=canvas.width,H=canvas.height;c.clearRect(0,0,W,H);c.fillStyle="#111820";c.fillRect(0,0,W,H);var front=num("chassis_head_m",.4791),rear=num("chassis_tail_m",.4791),width=num("chassis_width_m",.593),rcx=num("rotation_center_x_m",0),rcy=num("rotation_center_y_m",0),camx=num("camera_x_m",0),camy=num("camera_y_m",0),bodyCy=-rcy,minY=Math.min(0,bodyCy-width/2,camy),maxY=Math.max(0,bodyCy+width/2,camy),scale=Math.min((W-100)/Math.max(.1,front+rear),(H-100)/Math.max(.1,maxY-minY));scale=Math.max(50,Math.min(420,scale));var ox=50+rear*scale,oy=50+maxY*scale;c.strokeStyle="#2f7cff";c.fillStyle="rgba(47,124,255,.22)";c.lineWidth=3;var rx=ox-rear*scale,ry=oy-(bodyCy+width/2)*scale,rw=(front+rear)*scale,rh=width*scale;c.fillRect(rx,ry,rw,rh);c.strokeRect(rx,ry,rw,rh);c.strokeStyle="#58e1c1";c.lineWidth=3;c.beginPath();c.moveTo(ox-12,oy);c.lineTo(ox+12,oy);c.moveTo(ox,oy-12);c.lineTo(ox,oy+12);c.stroke();c.fillStyle="#58e1c1";c.font="bold 13px sans-serif";c.fillText("rotation center / base (0,0)",Math.min(ox+14,W-210),Math.max(20,oy-12));c.fillStyle="#aab8c8";c.font="12px sans-serif";c.fillText("model shape RC = ("+rcx.toFixed(4)+", "+rcy.toFixed(4)+") m",16,H-18);var cx=ox+camx*scale,cy=oy-camy*scale;c.fillStyle="#ffb31a";c.beginPath();c.arc(cx,cy,7,0,Math.PI*2);c.fill();c.strokeStyle="#ffce69";c.beginPath();c.moveTo(ox,oy);c.lineTo(cx,cy);c.stroke();c.fillStyle="#ffce69";c.fillText("camera",Math.min(cx+9,W-55),Math.max(18,cy-7));c.fillStyle="#dbe6f2";c.font="bold 14px sans-serif";var mn=form.elements.model_name?String(form.elements.model_name.value||"AMR"):"AMR";c.fillText(mn+"  "+(front+rear).toFixed(4)+" × "+width.toFixed(4)+" m",16,24);c.fillStyle="#96a8ba";c.font="12px sans-serif";c.fillText("Front "+front.toFixed(4)+" m / Rear "+rear.toFixed(4)+" m",16,43);}'
                'function bytesToB64Url(bytes){var s="",step=8192;for(var i=0;i<bytes.length;i+=step){var sub=bytes.subarray(i,Math.min(bytes.length,i+step));s+=String.fromCharCode.apply(null,sub);}return btoa(s).replace(/\\+/g,"-").replace(/\\//g,"_").replace(/=+$/g,"");}'
                'function uploadId(){var a=new Uint8Array(16);if(window.crypto&&window.crypto.getRandomValues)window.crypto.getRandomValues(a);else for(var i=0;i<a.length;i++)a[i]=Math.floor(Math.random()*256);return Array.from(a).map(function(v){return v.toString(16).padStart(2,"0");}).join("");}'
                'fileInput.addEventListener("change",async function(){var f=fileInput.files&&fileInput.files[0];if(!f){statusEl.textContent="새 모델 파일을 선택하지 않았습니다.";draw();return;}try{if(!/\\.model$/i.test(f.name))throw new Error(".model 파일만 선택할 수 있습니다");if(f.size<1||f.size>MAX_MODEL_BYTES)throw new Error("파일 크기는 1 byte ~ "+MAX_MODEL_BYTES+" bytes여야 합니다");var text=await f.text(),root=JSON.parse(text),v=parseModel(root,f.name);apply(v);statusEl.textContent="파싱 성공: "+f.name+" · "+f.size.toLocaleString()+" bytes · 저장 전 미리보기입니다. 서버가 저장 시 다시 검증합니다.";statusEl.style.color="#65d9a6";}catch(e){fileInput.value="";statusEl.textContent="모델 파싱 실패: "+String(e&&e.message||e);statusEl.style.color="#ff7a8a";} });'
                'form.addEventListener("input",function(){draw();});draw();'
                'form.addEventListener("submit",async function(ev){var f=fileInput.files&&fileInput.files[0];if(!f)return;ev.preventDefault();var pw=form.elements.reauth_password?String(form.elements.reauth_password.value||""):"";if(!pw){statusEl.textContent="WebUI 로그인 비밀번호를 입력하세요.";return;}saveBtn.disabled=true;try{if(!/\\.model$/i.test(f.name))throw new Error(".model 파일만 선택할 수 있습니다");var bytes=new Uint8Array(await f.arrayBuffer());if(bytes.length<1||bytes.length>MAX_MODEL_BYTES)throw new Error("model file size invalid");var total=Math.ceil(bytes.length/CHUNK_BYTES),id=uploadId();for(var i=0;i<total;i++){statusEl.textContent="모델 업로드/검증 중 "+(i+1)+" / "+total;var chunk=bytes.subarray(i*CHUNK_BYTES,Math.min(bytes.length,(i+1)*CHUNK_BYTES)),q=new URLSearchParams();q.set("csrf_token",CSRF);q.set("robot",ROBOT);q.set("reauth_password",pw);q.set("upload_id",id);q.set("chunk_index",String(i));q.set("chunk_total",String(total));q.set("file_size",String(bytes.length));q.set("original_name",f.name);q.set("chunk_b64",bytesToB64Url(chunk));if(i===total-1){["camera_serial","camera_rotation_deg","camera_x_m","camera_y_m","camera_z_m","camera_roll_deg","camera_pitch_deg","camera_yaw_deg","final_base_wall_distance_m","straight_only_entry_gate_enabled","straight_only_entry_wall_distance_m"].forEach(function(n){q.set(n,form.elements[n]?String(form.elements[n].value||""):"");});}var r=await fetch("/seer/docking/model-upload",{method:"POST",credentials:"same-origin",cache:"no-store",headers:{"Content-Type":"application/x-www-form-urlencoded;charset=UTF-8"},body:q.toString()}),j={};try{j=await r.json();}catch(_e){}if(!r.ok||!j.ok)throw new Error(j.error||("업로드 실패 (HTTP "+r.status+")"));}window.location.href=RETURN_TO+"&msg="+encodeURIComponent(".model 서버 검증/저장 완료 · 다음 PREVIEW/LIVE부터 해당 IP에 적용됩니다.");}catch(e){statusEl.textContent="저장 실패: "+String(e&&e.message||e);statusEl.style.color="#ff7a8a";saveBtn.disabled=false;}});'
                '})();</script>'
            )
            profile_form += profile_upload_script

            calibration_panel = ""  # Extrinsic calibration wizard removed from Camera Docking UI.
            marker_target_text_by_mode = {}
            for target_mode, label in marker_target_labels.items():
                try:
                    m_status_path, _ = _docking_runtime_paths(web, key)
                    target_obj = None
                    target_file = None
                    if m_status_path is not None:
                        effective = profile_context.get("effective", {})
                        target_file = marker_target_path(Path(m_status_path).parent, dock_mode=target_mode)
                        target_obj = load_marker_target(
                            target_file,
                            robot_ip=_docking_robot_ip(web, key),
                            tag_id=int(effective.get("tag_id", 4)),
                        )
                    if target_obj is not None:
                        marker_target_text_by_mode[target_mode] = _saved_marker_text(target_mode, target_obj, target_file)
                    else:
                        marker_target_text_by_mode[target_mode] = f"{label}: 미등록 (별도 PREVIEW 저장 필요)"
                except (OSError, ValueError, TypeError, KeyError) as exc:
                    marker_target_text_by_mode[target_mode] = f"{label}: JSON 검증 실패 · {exc} (해당 모드 LIVE 차단)"
            marker_target_rows = "".join(
                f'<p><strong id="dock-marker-saved-{mode}">{render.esc(value)}</strong></p>'
                for mode, value in marker_target_text_by_mode.items()
            )
            # Read configured finish tolerances independently of a taught target.
            tolerance_settings = {'x_tolerance_m': 0.0015, 'z_tolerance_m': 0.001,
                                  'yaw_tolerance_deg': 1.0, 'final_approach_speed_mps': 0.005}
            tolerance_error = ''
            try:
                tol_status_path, _ = _docking_runtime_paths(web, key)
                if tol_status_path is not None:
                    tolerance_settings = load_marker_tolerances(
                        Path(tol_status_path).parent, robot_ip=_docking_robot_ip(web, key))
            except (ValueError, OSError, TypeError) as exc:
                tolerance_error = str(exc)
            tol_x = float(tolerance_settings['x_tolerance_m']) * 1000.0
            tol_z = float(tolerance_settings['z_tolerance_m']) * 1000.0
            tol_yaw = float(tolerance_settings['yaw_tolerance_deg'])
            final_speed_mm_s = float(tolerance_settings['final_approach_speed_mps']) * 1000.0
            tolerance_title = f'X ±{tol_x:g}mm / Z ±{tol_z:g}mm / 각도 ±{tol_yaw:g}°'
            steering_cal_panel = ""  # Pre-dock two-snapshot verification UI removed.
            marker_target_panel = (
                f'<div class="section"><h3>마커 정답 위치 저장 · {tolerance_title}</h3>'
                '<p class="muted">AMR을 원하는 도킹 지점에 고정하고 PREVIEW를 먼저 실행하세요. '
                'RGB-D 마커 X/Z/각도가 최소 15프레임 안정적이면 LiDAR 벽 거리 없이도 저장할 수 있습니다. '
                '카메라 Y(상하)는 기록만 하며 완료 조건에서는 제외합니다. '
                '이 기능은 기존 장애물·비상정지 안전 조건을 변경하지 않습니다.</p>'
                f'{marker_target_rows}'
                '<p class="muted">2번·3번·4번 및 5번의 1차·2차 정답은 각각 별도 폴더/JSON으로 보관합니다. 미리보기 또는 저장 대상을 바꾸면 두 선택이 함께 바뀌며, 실행 중인 PREVIEW의 정답도 자동 전환됩니다.</p>'
                '<p id="dock-marker-capture">PREVIEW 실행 후 정답 후보 안정성 대기</p>'
                '<form method="post" action="/seer/docking/marker-tolerance/save" style="display:flex;gap:8px;flex-wrap:wrap;align-items:end">'
                f'<input type="hidden" name="csrf_token" value="{csrf}">'
                f'<input type="hidden" name="robot" value="{render.esc(key)}">'
                f'<label>ΔX 허용오차 (mm) <input type="number" step="0.1" min="0.2" max="10" name="x_tolerance_mm" value="{tol_x:g}" required></label>'
                f'<label>ΔZ 허용오차 (mm) <input type="number" step="0.1" min="0.2" max="10" name="z_tolerance_mm" value="{tol_z:g}" required></label>'
                f'<label>각도 허용오차 (°) <input type="number" step="any" name="yaw_tolerance_deg" value="{tol_yaw}" required></label>'
                f'<label>최종 접근속도 상한 (2번·3번, mm/s) <input type="number" step="0.5" min="0.5" max="10" name="final_approach_speed_mm_s" value="{final_speed_mm_s:g}" required></label>'
                '<label>WebUI 비밀번호 <input type="password" name="reauth_password" required autocomplete="current-password"></label>'
                '<button class="btn" type="submit">마커 도킹 설정 저장</button>'
                '</form>'
                f'<small class="muted">{render.esc(tolerance_error) if tolerance_error else "AMR별로 저장 · 다음 marker LIVE부터 적용 · classic 도킹에는 영향 없음"}</small>' 
                '<p id="dock-marker-errors">LIVE 도킹 시 ΔX / ΔZ / Δ각도 표시</p>'
                '<p id="dock-marker-comparison" style="font-weight:600;color:#70d1ff">저장값과 실시간 PnP 비교 대기</p>'
                '<p id="dock-marker-stability" class="muted">최근 PnP 제어 필터 상태 대기</p>'
                '<p id="dock-marker-steering" class="muted">X·각도 조향 계산 / 실주행 방향 확인 예정</p>'
                '<form id="dock-marker-save-form" method="post" action="/seer/docking/marker-target/save" style="display:flex;gap:8px;flex-wrap:wrap;align-items:end">'
                f'<input type="hidden" name="csrf_token" value="{csrf}">'
                f'<input type="hidden" name="robot" value="{render.esc(key)}">'
                '<label>저장할 방식 <select id="dock-save-target-mode" name="marker_target_mode">'
                '<option value="marker">2번 · 완전 삽입 위치 정답</option>'
                '<option value="marker_charge_creep">3번 · 핀 삽입 직전 위치 정답</option>'
                '<option value="marker_pin_insert">4번 · 핀 진입 전 정답 (삽입 중 보정)</option>'
                '<option value="marker_two_stage">5번 · 1차 핀 진입 전 정답</option>'
                '<option value="marker_two_stage_final">5번 · 2차 완전 삽입 정답</option>'
                '<option value="marker_reapproach">6번 · 완전 삽입 정답 (1회 복귀·재도킹)</option>'
                '</select></label>'
                '<label>웹UI 로그인 비밀번호 재확인 <input type="password" name="reauth_password" required autocomplete="current-password"></label>'
                '<button id="dock-marker-save-button" class="btn warning" type="submit" disabled>선택한 방식의 정답 JSON 저장</button>'
                '<span id="dock-marker-save-ready" class="muted">선택한 방식의 미리보기 확인 대기</span>'
                '<span id="dock-marker-save-result" role="status"></span>'
                '</form>'
                '<small class="muted">새 정답은 다음 LIVE 도킹부터 적용됩니다. 한 번의 프레임을 저장하지 않으며, 센서의 실제 1mm 정밀도는 별도 실측 검증이 필요합니다.</small>'
                '</div>'
            )

            from .reapproach_docking import load_settings as load_reapproach_settings
            mode6_trigger, mode6_error = 50., ""
            try:
                mode6_status_path, _ = _docking_runtime_paths(web, key)
                if mode6_status_path is not None:
                    mode6_trigger = load_reapproach_settings(Path(mode6_status_path).parent, robot_ip=_docking_robot_ip(web, key))["trigger_dz_mm"]
            except (ValueError, OSError, TypeError) as exc:
                mode6_error = str(exc)
            marker_target_panel += (
                '<div class="section"><h3>6번 · 1회 복귀 후 재도킹 설정</h3>'
                '<p>완전 삽입 정답을 6번에 저장하세요. 접근 중 현재 PnP Z − 정답 Z가 설정값에 도달하면 정지하고, Auto Charge의 도킹 직전 랜드마크로 복귀합니다. VDA 도착·실정지 확인 후 같은 정답으로 끝까지 도킹합니다. 복귀는 매 실행 1회이며 두 번째 접근에서는 반복하지 않습니다. 복귀 도착·실정지 확인 후 DO2 ON·충전기 수동 START를 확인하고 2차 도킹을 시작합니다. 최종 정답 PASS 후 추가 ΔZ 전진은 하지 않습니다.</p>'
                '<form method="post" action="/seer/docking/reapproach-settings/save" style="display:flex;gap:8px;flex-wrap:wrap;align-items:end">'
                f'<input type="hidden" name="csrf_token" value="{csrf}"><input type="hidden" name="robot" value="{render.esc(key)}">'
                f'<label>6번 · 복귀 시작 ΔZ (mm)<input type="number" name="reapproach_trigger_dz_mm" min="1" max="500" step="0.1" value="{mode6_trigger:g}" required></label>'
                '<label>WebUI 비밀번호<input type="password" name="reauth_password" required autocomplete="current-password"></label>'
                '<button class="btn" type="submit">6번 복귀 ΔZ 저장</button></form>'
                f'<small class="muted">{render.esc(mode6_error) if mode6_error else "AMR별 저장 · 기본 +50mm · 다음 6번 LIVE/SQL/자동충전부터 공통 적용"}</small></div>'
            )

            from .heading_docking_ui import panel as heading_panel
            marker_target_panel += heading_panel(web, key, csrf, render, _docking_runtime_paths, _docking_robot_ip)

            preview_form = (
                '<form method="post" action="/seer/docking/action" data-dock-async="1" style="display:grid;gap:8px">'
                f'<input type="hidden" name="csrf_token" value="{csrf}">'
                f'<input type="hidden" name="robot" value="{render.esc(key)}">'
                '<input type="hidden" name="action_type" value="seerCameraDockPreview">'
                '<label>미리보기 정답 선택 <select id="dock-preview-target-mode" name="marker_target_mode">'
                '<option value="marker">2번 · 완전 삽입 위치</option>'
                '<option value="marker_charge_creep">3번 · 핀 삽입 직전</option>'
                '<option value="marker_pin_insert">4번 · 핀 삽입 보정</option>'
                '<option value="marker_two_stage">5번 · 1차 핀 진입 전</option>'
                '<option value="marker_two_stage_final">5번 · 2차 완전 삽입</option>'
                '<option value="marker_reapproach">6번 · 완전 삽입</option>'
                '</select></label>'
                f'<input type="hidden" name="return_to" value="{render.esc(return_to)}">'
                '<input type="hidden" name="max_runtime_s" value="300">'
                '<button class="btn" type="submit">알고리즘 미리보기 시작</button>'
                '<small class="muted">카메라/PnP/법선축/도킹 제어값만 계산하며 AMR에는 모션 명령을 보내지 않습니다.</small>'
                '</form>'
            )
            live_form = (
                '<form method="post" action="/seer/docking/action" data-dock-async="1" style="display:grid;gap:8px">'
                f'<input type="hidden" name="csrf_token" value="{csrf}">'
                f'<input type="hidden" name="robot" value="{render.esc(key)}">'
                '<input type="hidden" name="action_type" value="seerCameraDock">'
                f'<input type="hidden" name="return_to" value="{render.esc(return_to)}">'
                '<label>도킹 방식 <select id="dock-live-mode" name="dock_mode">'
                '<option value="classic" selected>기존 도킹 (LiDAR + 카메라)</option>'
                f'<option value="marker">2번 · 카메라 정렬 후 정지 ({tolerance_title})</option>'
                '<option value="marker_charge_creep">3번 · 정답 PASS → DO2 ON → 목표 ΔZ까지 기존 직진</option>'
                '<option value="marker_pin_insert">4번 · 핀 진입 전 PASS → DO2 ON → ΔX·각도 보정 삽입</option>'
                '<option value="marker_two_stage">5번 · 1차 정답 PASS → DO2/충전 시작 → 2차 완전 삽입 정답</option>'
                '<option value="marker_reapproach">6번 · 설정 ΔZ → 직전 위치 복귀 1회 → 완전 삽입 정답</option>'
                '<option value="marker_heading_align">7번 · 맵 시작각 정렬 → 기존 3번 도킹</option>'
                '</select></label>'
                '<small class="muted">5번: 1차 핀 진입 전과 2차 완전 삽입 정답을 각각 PREVIEW에서 저장하세요. 1차 성공 후 DO2 ON 실출력과 충전기 수동모드·충전 시작을 확인하고 2차 정답의 ΔX/ΔZ/각도를 보며 전진합니다. 2차 전체 최대속도는 DO2 ON 후 전진 속도입니다. 충전 신호가 먼저 들어와도 2차 정답까지 정렬하며, 2차 정답에서 정지하고 추가 전진은 하지 않습니다. 3·4번의 정지 목표 ΔZ 입력은 5번에 적용되지 않습니다.</small>'
                '<small class="muted">4번 v24: 별도로 저장한 핀 진입 전 정답으로 1차 정렬 후 같은 정답의 ΔX·각도를 보며 목표 ΔZ까지 삽입합니다. 4번 삽입은 최대 5mm/s, 미세 회전 최대 0.2°/s이며 오차가 커지거나 유효 마커가 없으면 정지합니다. 3번은 기존 동작을 유지합니다.</small>'
                '<small class="muted">3번 v19: 미리보기 종료와 카메라 해제 후 도킹 시작 · 카메라 기본 접근 속도 1.25배 · DO2 ON 전 마지막 DZ 12mm부터 최대 1.875mm/s로 마무리하며 위 최종 전진속도가 더 느리면 그 값을 상한으로 사용합니다. 정렬 완료 직전과 마커 재인식 후에도 근접 속도를 높이지 않습니다. Auto Charge에 저장한 충전기 IP로 카메라 정렬 전에 수동 모드·충전 START를 준비하며 정렬 PASS 후 DO2 ON을 확인하고 아래 설정 속도로 IMU 직진합니다. charging 신호와 관계없이 처음부터 끝까지 같은 속도로 전진하고 실시간 카메라 ΔZ가 목표값에 도달하면 정지합니다. 목표 ΔZ 도달과 AMR 정지를 확인한 뒤 현재 charging=true이면 완료합니다. 새 충전 신호를 다시 요구하지 않습니다. 시간 초과/안전 정지는 즉시 중단합니다.</small>'
                '<small class="muted">랜드마크까지 이동한 경우 기존 이동을 마무리하고 AMR의 실제 정지를 확인한 뒤 카메라 도킹을 시작합니다. DO2 ON 후에는 도킹이 끝날 때까지 일반 자동 OFF와 충전기 자동모드 전환을 보류합니다. DO2가 OFF로 바뀌면 다시 ON하고 최대 3초 동안 실출력을 확인합니다. 충전기 시작 상태가 풀리면 재시작을 요청하고 최대 3초 동안 실상태를 확인합니다. 중지·취소·비상정지·BLOCKED는 그대로 적용됩니다.</small>'
                '<input type="hidden" name="max_runtime_s" value="300">'
                '<input type="hidden" name="post_charge_push_distance_mm" '
                f'value="{float((getattr(web, "_seer_member_bindings", {}) or {}).get(key, {}).get("post_charge_push_distance_mm", 2.0)):g}">'
                '<label>3·4·7번 · DO2 ON 후 정지 목표 ΔZ (mm)<input type="number" name="post_charge_target_dz_mm" '
                f'value="{float((getattr(web, "_seer_member_bindings", {}) or {}).get(key, {}).get("post_charge_target_dz_mm", -19.5)):g}" min="-100" max="0" step="0.1" required></label>'
                '<label>3·4·5·7번 · DO2 ON 후 전진 속도 (mm/s) / 5번 2차 최대속도<input type="number" name="post_charge_push_speed_mmps" '
                f'value="{float((getattr(web, "_seer_member_bindings", {}) or {}).get(key, {}).get("post_charge_push_speed_mps", 0.02)) * 1000.0:g}" min="1" max="20" step="0.1" required></label>'
                '<small class="muted">ΔZ = 현재 PnP Z − 저장한 정답 Z. 전진하면 ΔZ가 감소하며 기본 -19.5mm는 정지 지점입니다(19.5mm 추가 이동 뜻 아님). 속도 기본 20mm/s · 목표와 속도는 이번 실행에 적용됩니다. 재시작 후 기본값은 Auto Charge에서 저장하세요.</small>'
                '<label>3·4·5·6·7번 · PASS 후 충전 확인 제한시간 (초)<input type="number" name="charging_timeout_s" value="100" min="1" max="300" step="1"></label>'
                '<small class="muted">IMU·전진·정지 통신 응답 제한은 각 10초입니다. 충전 확인 제한시간은 통신 복구 중에도 계속 계산됩니다.</small>'
                '<label class="confirm"><input type="checkbox" name="confirm" required> 실제 AMR 이동 확인</label>'
                '<button class="btn danger" type="submit">도킹 시작 · Action</button>'
                '<small class="muted">정답 마커 모드는 미리 JSON 저장이 필요하며, 직진 중 미세 회전만 수행합니다. '
                'marker 모드에서는 Python의 RealSense Depth ROI 0.25m 정지 판정을 적용하지 않습니다. SEER BLOCKED/비상정지/모터 상태 보호는 유지합니다. '
                'PnP 유효 측정과 SEER 안전 정지 조건을 만족하면 원거리에서도 접근합니다.</small>'
                '<small class="muted">seerCameraDock instantAction으로 실행합니다. PREVIEW가 실행 중이면 먼저 카메라를 정상 종료한 뒤 LIVE로 자동 전환합니다. LIVE 실행은 RGB+Depth 영상과 v/w·모터 RPM·SEER 속도를 자동 기록합니다.</small>'
                '</form>'
            )
            stop_form = (
                '<form method="post" action="/seer/docking/action" data-dock-cancel="1" style="display:grid;gap:8px">'
                f'<input type="hidden" name="csrf_token" value="{csrf}">'
                f'<input type="hidden" name="robot" value="{render.esc(key)}">'
                '<input type="hidden" name="action_type" value="seerCancelActiveAction">'
                f'<input type="hidden" name="return_to" value="{render.esc(return_to)}">'
                '<button class="btn warning" type="submit">도킹 / 미리보기 중지</button>'
                '<small class="muted">실행 중인 standalone Action을 취소하고 LIVE 도킹이면 안전정지를 요청합니다.</small>'
                '</form>'
            )

            if status.get("tag_visible"):
                tag_tracker_text = (
                    "TRACKING / CTRL OK"
                    if status.get("tag_control_valid")
                    else "TRACKING / CTRL REJECT"
                )
            elif status.get("tag_display_held"):
                tag_tracker_text = (
                    f"HOLD {float(status.get('tag_display_age_ms', 0.0) or 0.0):.0f} ms"
                )
            else:
                tag_tracker_text = "-"

            status_rows = (
                f'<tr><th>Action 상태</th><td id="dock-status">{render._pill(status_text, pill_class)}</td><th>모드</th><td id="dock-mode">{render.esc(run_mode)}</td></tr>'
                f'<tr><th>Phase</th><td><code id="dock-phase">{render.esc(phase)}</code></td><th>업데이트</th><td id="dock-age">{render.esc(age_text)} 전</td></tr>'
                f'<tr><th>IP별 Dock profile</th><td id="dock-profile-state">{"APPLIED" if status.get("docking_profile_applied") else "BASE"} · {render.esc(str(status.get("docking_profile_robot_ip", "-") or "-"))}</td><th>Model / Camera</th><td id="dock-profile-geometry">{render.esc(str(status.get("robot_model_name", "-") or "-"))} · cam=({render.esc(_docking_value(status.get("camera_mount_x_m"), digits=4))}, {render.esc(_docking_value(status.get("camera_mount_y_m"), digits=4))}, {render.esc(_docking_value(status.get("camera_mount_z_m"), digits=4))}) m</td></tr>'
                f'<tr><th>정렬 검증</th><td id="dock-verify">CENTER={"LOCKED" if status.get("centerline_verified") else "-"} · YAW={render.esc(_docking_value(status.get("yaw_hold_elapsed_s"), digits=1, suffix="s"))}/{render.esc(_docking_value(status.get("yaw_hold_required_s"), digits=1, suffix="s"))}</td><th>Straight latch</th><td id="dock-straight-latch">{"LOCKED" if status.get("straight_axis_latched") else "-"}</td></tr>'
                f'<tr><th>AXIS LOCK</th><td id="dock-axis-freeze-state">{"LOCKED / FROZEN" if status.get("axis_lock_state") else "ACQUIRING"}</td><th>CAMERA+YAW ALIGN</th><td id="dock-camera-yaw-state">{"ACTIVE" if status.get("camera_yaw_align_active") else "-"}</td></tr>'
                f'<tr><th>ENTRY GATE</th><td id="dock-entry-gate">{(("target=" + render.esc(_docking_value(status.get("entry_gate_wall_distance_m"), digits=2, suffix=" m")) + " · " + ("REACHED" if status.get("entry_gate_reached") else "OUTSIDE")) if status.get("entry_gate_enabled", True) else "OFF")}</td><th>STRAIGHT LOCK</th><td id="dock-straight-lock-state">{"LOCKED · w=0" if status.get("straight_lock_state") else "-"}</td></tr>'
                f'<tr><th>Tag tracker</th><td id="dock-tag">{render.esc(tag_tracker_text)}</td><th>Axis lock</th><td id="dock-axis-lock">{"LOCKED" if status.get("axis_pose_locked") else "-"}</td></tr>'
                f'<tr><th>Axis distance</th><td id="dock-axis-distance">{render.esc(_docking_value(status.get("axis_distance_m"), suffix=" m"))}</td><th>Axis error</th><td id="dock-axis-error">{render.esc(_docking_value(None if status.get("axis_error_m") is None else float(status.get("axis_error_m"))*1000.0, suffix=" mm"))}</td></tr>'
                f'<tr><th>Yaw error</th><td id="dock-yaw">{render.esc(_docking_value(status.get("yaw_error_deg"), digits=2, suffix="°"))}</td><th>DU</th><td id="dock-du">{render.esc(_docking_value(status.get("du_error_px"), digits=1, suffix=" px"))}</td></tr>'
                f'<tr><th>Pose source</th><td id="dock-pose-source-table">{render.esc(str(status.get("display_pose_source", status.get("pose_measurement_source", "-")) or "-"))}</td><th>Pose quality</th><td id="dock-pose-quality">conf={render.esc(_docking_value(status.get("pose_measurement_confidence"), digits=2))} · plane={render.esc(_docking_value(status.get("wall_plane_rms_mm"), digits=2, suffix=" mm"))} · yaw σ={render.esc(_docking_value(status.get("pose_yaw_sigma_deg"), digits=2, suffix="°"))}</td></tr>'
                f'<tr><th>SEER localization</th><td id="dock-seer-loc">x={render.esc(_docking_value(status.get("seer_map_x_m"), digits=3, suffix=" m"))} · y={render.esc(_docking_value(status.get("seer_map_y_m"), digits=3, suffix=" m"))} · yaw={render.esc(_docking_value(status.get("seer_map_yaw_deg"), digits=2, suffix="°"))}</td><th>Localization score</th><td id="dock-seer-loc-score">{render.esc(_docking_value(status.get("seer_localization_score"), digits=2))}</td></tr>'
                f'<tr><th>수동 단계</th><td id="dock-manual-stage">{render.esc(str(status.get("manual_stage", "-") or "-"))}</td><th>직진 heading source</th><td id="dock-straight-source">{render.esc(str(status.get("straight_heading_source", "-") or "-"))}</td></tr>'
                f'<tr><th>WORLD AXIS</th><td id="dock-world-axis">{"LOCKED" if status.get("world_axis_locked") else "ACQUIRING"} · {render.esc(str(status.get("world_axis_lock_source", "-") or "-"))}</td><th>AXIS 샘플</th><td id="dock-world-axis-samples">{render.esc(str(status.get("world_axis_lock_samples", 0)))} / {render.esc(str(status.get("world_axis_lock_required_samples", 0)))}</td></tr>'
                f'<tr><th>Continuous axis</th><td id="dock-cont-axis">{render.esc(str(status.get("continuous_axis_status", "-") or "-"))} · Δ={render.esc(_docking_value(status.get("continuous_axis_candidate_delta_mm"), digits=2, suffix=" mm"))}</td><th>Final axis freeze</th><td id="dock-cont-axis-freeze">{"FROZEN" if status.get("continuous_axis_frozen") else "TRACKING"} · RC→wall {render.esc(_docking_value(status.get("continuous_axis_freeze_wall_distance_m"), digits=2, suffix=" m"))}</td></tr>'
                f'<tr><th>직진 Target / Current</th><td id="dock-straight-heading">{render.esc(_docking_value(status.get("straight_target_heading_deg"), digits=3, suffix="°"))} / {render.esc(_docking_value(status.get("straight_current_heading_deg"), digits=3, suffix="°"))}</td><th>Heading error</th><td id="dock-straight-error">{render.esc(_docking_value(status.get("straight_heading_error_deg"), digits=3, suffix="°"))}</td></tr>'
                f'<tr><th>직선 이탈량</th><td id="dock-straight-cross">{render.esc(_docking_value(None if status.get("straight_cross_track_m") is None else float(status.get("straight_cross_track_m"))*1000.0, digits=1, suffix=" mm"))}</td><th>Camera steering</th><td id="dock-straight-camera">{"OFF" if status.get("straight_camera_steering") is False else "-"}</td></tr>'
                f'<tr><th>LiDAR wall</th><td id="dock-lidar-wall">dist={render.esc(_docking_value(status.get("lidar_wall_distance_m"), digits=3, suffix=" m"))} · rms={render.esc(_docking_value(status.get("lidar_wall_rms_mm"), digits=1, suffix=" mm"))}</td><th>LiDAR stream</th><td id="dock-lidar-stream">pts={render.esc(str(status.get("laser_point_count", 0) or 0))} · age={render.esc(_docking_value(status.get("laser_age_ms"), digits=0, suffix=" ms"))} · {render.esc(str(status.get("laser_source", "-") or "-"))}</td></tr>'
                f'<tr><th>LiDAR NetProtocol</th><td id="dock-lidar-param">laserStep={render.esc(str(status.get("laser_step_param", "-") if status.get("laser_step_param") is not None else "-"))} · attempts={render.esc("→".join(str(x) for x in (status.get("laser_attempts") or [])))}</td><th>LiDAR diagnostic</th><td id="dock-lidar-diag" style="font-size:12px;word-break:break-all">{render.esc(" | ".join(str(x) for x in (status.get("laser_diagnostics") or [])[-3:]) or "-")}</td></tr>'
                f'<tr><th>IMU attitude</th><td id="dock-imu-attitude">yaw={render.esc(_docking_value(status.get("imu_yaw_deg"), digits=2, suffix="°"))} · roll={render.esc(_docking_value(status.get("imu_roll_deg"), digits=2, suffix="°"))} · pitch={render.esc(_docking_value(status.get("imu_pitch_deg"), digits=2, suffix="°"))}</td><th>IMU fusion</th><td id="dock-imu-fusion">age={render.esc(_docking_value(status.get("imu_age_ms"), digits=0, suffix=" ms"))} · ω={render.esc(_docking_value(status.get("imu_yaw_rate_rps"), digits=4, suffix=" rad/s"))} · {render.esc(str(status.get("imu_yaw_fusion_source", "-") or "-"))}</td></tr>'
                f'<tr><th>Depth pose diagnostic</th><td id="dock-depth-pose">X={render.esc(_docking_value(status.get("rgbd_axis_distance_m"), digits=3, suffix=" m"))} · Y={render.esc(_docking_value(None if status.get("rgbd_axis_error_m") is None else float(status.get("rgbd_axis_error_m"))*1000.0, digits=1, suffix=" mm"))}</td><th>Fusion correction</th><td id="dock-fusion-correction">Δpos={render.esc(_docking_value(None if status.get("fusion_innovation_position_m") is None else float(status.get("fusion_innovation_position_m"))*1000.0, digits=1, suffix=" mm"))} · Δyaw={render.esc(_docking_value(status.get("fusion_innovation_yaw_deg"), digits=2, suffix="°"))}</td></tr>'
                f'<tr><th>Tag depth</th><td id="dock-depth">{render.esc(_docking_value(status.get("tag_depth_m"), suffix=" m"))}</td><th>최종 RC→wall</th><td id="dock-final-wall">{render.esc(_docking_value(status.get("final_base_wall_distance_m"), digits=3, suffix=" m"))}</td></tr>'
                f'<tr><th>Depth clearance</th><td id="dock-clearance">{render.esc(_docking_value(status.get("clearance_m"), suffix=" m"))}</td><th>LiDAR wall / target</th><td id="dock-wall-target">{render.esc(_docking_value(status.get("lidar_wall_distance_m"), digits=3, suffix=" m"))} / {render.esc(_docking_value(status.get("final_base_wall_distance_m"), digits=3, suffix=" m"))}</td></tr>'
                f'<tr><th>Target v / w</th><td id="dock-target">{render.esc(_docking_value(status.get("target_v_mps")))} / {render.esc(_docking_value(status.get("target_w_rps")))}</td><th id="dock-sent-label">Sent v / w</th><td id="dock-sent">{render.esc(_docking_value(status.get("sent_v_mps")))} / {render.esc(_docking_value(status.get("sent_w_rps")))}</td></tr>'
                f'<tr><th>SEER vx / w</th><td id="dock-seer">{render.esc(_docking_value(status.get("seer_vx_mps")))} / {render.esc(_docking_value(status.get("seer_w_rps")))}</td><th>Safety</th><td id="dock-safety">blocked={int(bool(status.get("blocked", False)))} · emergency={int(bool(status.get("emergency", False)))}</td></tr>'
                f'<tr><th>Camera loop</th><td id="dock-camera-hz">{render.esc(_docking_value(status.get("camera_loop_hz"), digits=1, suffix=" Hz"))}</td><th>Web preview</th><td id="dock-preview-fps">{render.esc(_docking_value(status.get("preview_fps_actual"), digits=1, suffix=" FPS"))}</td></tr>'
                f'<tr><th>Camera profile</th><td id="dock-camera-profile">{render.esc(str(status.get("camera_profile", "-") or "-"))}</td><th>Camera probe</th><td id="dock-camera-probe">{render.esc(str(status.get("camera_probe_status", "-") or "-"))} · timeout={render.esc(_docking_value(status.get("camera_open_timeout_s"), digits=1, suffix=" s"))}</td></tr>'
                f'<tr><th>Preview age</th><td id="dock-preview-age">{render.esc(_docking_value(status.get("preview_age_ms"), digits=0, suffix=" ms"))}</td><th>Dropped preview</th><td id="dock-preview-drop">{render.esc(str(status.get("preview_drop_count", 0) if status.get("preview_drop_count") is not None else 0))}</td></tr>'
                f'<tr><th>Telemetry source</th><td id="dock-telemetry-source">{render.esc(str(status.get("telemetry_source", "action-status") or "action-status"))}</td><th>Status write errors</th><td id="dock-status-errors">{render.esc(str(status.get("status_write_error_count", 0) if status.get("status_write_error_count") is not None else 0))}</td></tr>'
                f'<tr><th>Telemetry read</th><td id="dock-telemetry-read">{render.esc(str(status.get("telemetry_read_error", "OK") or "OK"))}</td><th>Session</th><td id="dock-session">{render.esc(str(status.get("session_id", "-") or "-")[:12])}</td></tr>'
                f'<tr><th>CONTROL port</th><td id="dock-control-port">connected={"?" if status.get("control_connected") is None else int(bool(status.get("control_connected")))} · reconnect={render.esc(str(status.get("control_reconnect_count", "-") if status.get("control_reconnect_count") is not None else "-"))} · latency={render.esc(_docking_value(status.get("control_latency_ms"), digits=1, suffix=" ms"))}</td><th>CONTROL probe</th><td id="dock-control-probe">{render.esc(str(status.get("control_probe_response", "-") or "-"))}</td></tr>'
                f'<tr><th>CONTROL error</th><td id="dock-control-error">{render.esc(str(status.get("control_last_error", "-") or "-"))}</td><th>Motion error</th><td id="dock-motion-error">{render.esc(str(status.get("last_motion_error", "-") or "-"))}</td></tr>'
                f'<tr><th>Recording</th><td id="dock-recording">{"ON" if status.get("recording_active") else ("READY" if status.get("recording_enabled") else "OFF")}</td><th>Record session</th><td id="dock-recording-session">{render.esc(str(status.get("recording_session", "-") or "-"))}</td></tr>'
                f'<tr><th>기록 저장 오류</th><td colspan="3" id="dock-recording-error">{render.esc(str(status.get("recording_error", "-") or "-"))}</td></tr>'
                f'<tr><th>Recorded video</th><td id="dock-recording-video">{render.esc(str(status.get("recording_video_frames", 0) if status.get("recording_video_frames") is not None else 0))} frames · drop {render.esc(str(status.get("recording_video_drop_count", 0) if status.get("recording_video_drop_count") is not None else 0))}</td><th>Command log</th><td id="dock-recording-log">{render.esc(str(status.get("recording_telemetry_rows", 0) if status.get("recording_telemetry_rows") is not None else 0))} rows · drop {render.esc(str(status.get("recording_telemetry_drop_count", 0) if status.get("recording_telemetry_drop_count") is not None else 0))}</td></tr>'
            )
            recording_entries = _docking_recording_entries(web, key, limit=12)
            recording_rows = []
            for entry in recording_entries:
                meta = entry.get("meta", {}) if isinstance(entry.get("meta", {}), Mapping) else {}
                session_name = str(entry.get("session", "") or "")
                session_q = urllib.parse.quote(session_name, safe="")
                started = str(meta.get("started_at_iso", "-") or "-")
                if "T" in started:
                    started = started.replace("T", " ")[:23]
                rec_status = str(meta.get("status", "recording") or "recording")
                rec_phase = str(meta.get("phase", "-") or "-")
                duration_raw = meta.get("duration_s")
                try:
                    duration_text = f"{float(duration_raw):.1f}s" if duration_raw is not None else "-"
                except (TypeError, ValueError):
                    duration_text = "-"
                frames = int(meta.get("video_frames", 0) or 0)
                video_drop = int(meta.get("video_drop_count", 0) or 0)
                rows = int(meta.get("telemetry_rows", 0) or 0)
                actions = []
                if entry.get("video_exists"):
                    actions.append(f'<a class="btn ghost" target="_blank" href="/seer/docking/replay?robot={robot_q}&session={session_q}">재생</a>')
                    actions.append(f'<a class="btn ghost" href="/seer/docking/recording/file?robot={robot_q}&session={session_q}&name=camera_commands.avi">AVI</a>')
                if entry.get("csv_exists"):
                    actions.append(f'<a class="btn ghost" href="/seer/docking/recording/file?robot={robot_q}&session={session_q}&name=telemetry.csv">CSV</a>')
                if entry.get('final_pose_exists'):
                    actions.append(f'<a class="btn ghost" href="/seer/docking/recording/file?robot={robot_q}&session={session_q}&name=final_pose.csv">최종 오차 CSV</a>')
                actions.append(f'<a class="btn ghost" href="/seer/docking/recording/file?robot={robot_q}&session={session_q}&name=session.json">JSON</a>')
                recording_rows.append(
                    '<tr>'
                    f'<td>{render.esc(started)}</td><td><code>{render.esc(session_name)}</code></td>'
                    f'<td>{render.esc("정답 마커" if meta.get("dock_mode") == "marker" else "기존 방식")} · {render.esc(rec_status)} / {render.esc(rec_phase)}</td><td>{render.esc(duration_text)}</td>'
                    f'<td>{frames} frames · drop {video_drop}<br><small class="muted">{render.esc(_docking_human_bytes(entry.get("video_size", 0)))}</small></td>'
                    f'<td>{rows} rows<br><small class="muted">{render.esc(_docking_human_bytes(entry.get("csv_size", 0)))}</small></td>'
                    f'<td><div style="display:flex;gap:6px;flex-wrap:wrap">{"".join(actions)}</div></td>'
                    '</tr>'
                )
            recordings_html = (
                '<div class="section"><div style="display:flex;justify-content:space-between;gap:10px;align-items:center;flex-wrap:wrap">'
                '<div><h3 style="margin:0">LIVE 도킹 기록 (classic + 정답 마커)</h3><p class="muted" style="margin:5px 0 0">정답 마커 LIVE도 자동 기록합니다. CSV: 정답/현재 PnP X·Z·각도, ΔX·ΔZ·Δ각도, 계획·명령·SEER 보고 속도, PnP 거부 이유, 제어 차단 사유. AVI: RGB+Depth 영상과 수치 표시. 모터 RPM은 실제 회전 측정값이 아닌 명령 기준 추정치입니다. 실제 저항/핀 간섭은 이 기록만으로 확정할 수 없습니다.</p></div>'
                '<span id="dock-recordings-count" class="muted">최근 기록 ' + str(len(recording_entries)) + '개</span></div>'
                '<div class="table-wrap" style="margin-top:10px"><table><thead><tr><th>시작</th><th>Session</th><th>결과</th><th>시간</th><th>영상</th><th>명령 로그</th><th>보기 / 저장</th></tr></thead>'
                '<tbody id="dock-recordings-body">'
                + (''.join(recording_rows) if recording_rows else '<tr><td colspan="7" class="muted">아직 저장된 LIVE 도킹 기록이 없습니다.</td></tr>')
                + '</tbody></table></div></div>'
            )

            flash = render._flash(query or {})
            from .camera_mode_selection import load_selection, render_selected
            selection = {"preview_target_mode": "marker", "live_dock_mode": "classic"}
            selection_error = ""
            try:
                selection_path, _ = _docking_runtime_paths(web, key)
                if selection_path is not None:
                    selection = load_selection(Path(selection_path).parent, robot_ip=_docking_robot_ip(web, key))
            except (OSError, ValueError, TimeoutError) as exc:
                selection_error = str(exc)
            preview_form = render_selected(preview_form, "marker_target_mode", selection["preview_target_mode"])
            live_form = render_selected(live_form, "dock_mode", selection["live_dock_mode"])
            marker_target_panel = render_selected(marker_target_panel, "marker_target_mode", selection["preview_target_mode"])
            selection_cfg = json.dumps({"robot": key, "csrf": csrf, "url": "/seer/docking/mode-selection"}).replace(chr(60), chr(92) + 'u003c')
            selection_script = "<script>window.SeerCameraSelectionConfig=" + selection_cfg + ";" + Path(__file__).with_name("camera_mode_selection.js").read_text(encoding="utf-8") + "</script>"
            body = (
                '<style>'
                'details.seer-fold{border:1px solid #3a526a;border-radius:12px;overflow:hidden;background:rgba(255,255,255,.012)}'
                'details.seer-fold>summary{list-style:none;cursor:pointer;display:flex;gap:12px;align-items:center;justify-content:space-between;flex-wrap:wrap;padding:12px 14px;background:rgba(77,137,190,.10);border-radius:11px;font-weight:650}'
                'details.seer-fold>summary::-webkit-details-marker{display:none}'
                'details.seer-fold[open]>summary{border-bottom:1px solid #3a526a;border-radius:11px 11px 0 0;background:rgba(77,137,190,.16)}'
                '.seer-fold-badge{display:inline-flex;align-items:center;white-space:nowrap;padding:4px 9px;border:1px solid #55718c;border-radius:999px;background:#172432;color:#dbeaff;font-size:12px;font-weight:700}'
                'details.seer-fold .seer-fold-open{display:none}details.seer-fold[open] .seer-fold-closed{display:none}details.seer-fold[open] .seer-fold-open{display:inline}'
                'details.seer-fold-compact>summary{padding:8px 10px;font-size:13px}'
                '</style>'
                f'{flash}<div class="section"><div style="display:flex;justify-content:space-between;gap:12px;align-items:center;flex-wrap:wrap">'
                '<div><h2 style="margin:0">Camera Docking</h2>'
                '<p class="muted">RealSense + AprilTag · AMR 회전중심을 마커 중심 법선축에 맞추고 yaw 정렬 후 흔들림을 억제한 최종 접근을 수행합니다.</p></div>'
                f'{selector}</div></div>'
                '<div class="section"><h3>도킹 Action</h3>'
                f'<p id="dock-selection-result" role="status">{render.esc(selection_error) if selection_error else "선택은 AMR별로 저장되어 새로고침 후에도 유지됩니다"}</p>'
                '<p id="dock-preview-target-active" role="status"></p>'
                '<div style="display:grid;grid-template-columns:repeat(auto-fit,minmax(260px,1fr));gap:12px">'
                f'<div class="card">{preview_form}</div><div class="card">{live_form}</div><div class="card">{stop_form}</div>'
                '</div></div>'
                f'{calibration_panel}{steering_cal_panel}{marker_target_panel}'
                '<div class="section"><h3>실시간 카메라 + AMR 추종</h3>'
                '<p class="muted">예전처럼 카메라 영상과 AMR 회전중심 추종 Top View를 동시에 보면서 도킹 상태를 확인합니다. 상세 센서/PnP/RGB-D 값은 아래 상세 도킹 진단에만 남깁니다.</p>'
                '<div id="camera-amr-follow-grid" style="display:grid;grid-template-columns:minmax(0,1.15fr) minmax(0,1fr);gap:14px;align-items:stretch">'
                '<div class="card" style="padding:10px;overflow:hidden;min-width:0">' + preview_html + '<div style="display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-top:10px"><div><div class="muted" style="font-size:11px">CAMERA DU</div><div id="dock-camera-du-simple" style="font-size:1.2rem;font-weight:800">-</div></div><div><div class="muted" style="font-size:11px">CAMERA ANGLE</div><div id="dock-camera-angle-simple" style="font-size:1.2rem;font-weight:800">-</div></div></div></div>'
                '<div class="card" style="padding:10px;background:#111820;overflow:hidden;min-width:0"><div style="display:flex;justify-content:space-between;gap:8px;align-items:center;flex-wrap:wrap;margin-bottom:8px"><strong style="color:#fff">AMR 추종 / Top View</strong><span style="font-size:12px;color:#93a4b7">AprilTag 중심축 기준 회전중심 위치·자세</span></div><canvas id="dock-pose-canvas" width="900" height="430" style="display:block;width:100%;height:auto;min-height:360px;border:1px solid #314050;border-radius:10px;background:#111820"></canvas><div style="display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-top:10px"><div><div style="font-size:11px;color:#93a4b7">ROTATION CENTER DU</div><div id="dock-rotation-du-simple" style="font-size:1.2rem;font-weight:800;color:#fff">-</div></div><div><div style="font-size:11px;color:#93a4b7">ROTATION CENTER ANGLE</div><div id="dock-rotation-angle-simple" style="font-size:1.2rem;font-weight:800;color:#fff">-</div></div></div></div>'
                '</div>'
                '<style>@media(max-width:1100px){#camera-amr-follow-grid{grid-template-columns:1fr!important}#dock-pose-canvas{min-height:300px!important}}</style>'
                '</div>'
                '<details class="section seer-fold" id="camera-docking-diagnostics"><summary><span><strong>상세 도킹 진단</strong> <span class="muted">· 센서/제어 상세값 · 필요할 때 열기</span></span><span class="seer-fold-badge"><span class="seer-fold-closed">▶ 접힘 · 펼치기</span><span class="seer-fold-open">▼ 열림 · 접기</span></span></summary>'
                f'<div style="margin-top:12px"><p id="dock-message">{render.esc(message)}</p><div class="table-wrap"><table>{status_rows}</table></div></div></details>'
                f'{recordings_html}'
                '<details class="section seer-fold" id="camera-advanced-settings"><summary><span><strong>고급 설정</strong> <span class="muted">· AMR 모델 / Camera / 최종 RC→wall 거리 (.model 포함)</span></span><span class="seer-fold-badge"><span class="seer-fold-closed">▶ 접힘 · 클릭하여 펼치기</span><span class="seer-fold-open">▼ 열림 · 클릭하여 접기</span></span></summary>'
                f'<div style="margin-top:12px;padding:10px 12px;border:1px solid var(--border);border-radius:10px;background:var(--panel-2,rgba(255,255,255,.025))"><strong>현재 적용 기준</strong><p class="muted" style="margin:6px 0 0">AMR IP {render.esc(str(profile_context.get("robot_ip", "-") or "-"))} · model {render.esc(str(profile_model.get("name", "-") or "-"))} · camera_mount x={render.esc(_docking_value(profile_xyz[0], digits=4))} m, y={render.esc(_docking_value(profile_xyz[1], digits=4))} m, z={render.esc(_docking_value(profile_xyz[2], digits=4))} m · rotation center=({render.esc(_docking_value(profile_model.get("rotation_center_x_m"), digits=4))}, {render.esc(_docking_value(profile_model.get("rotation_center_y_m"), digits=4))}) m.</p></div>'
                f'{profile_form}'
                '</details>'
            )
            status_url = f"/seer/docking/status.json?robot={robot_q}"
            stream_url = f"/seer/docking/stream.mjpg?robot={robot_q}"
            recordings_url = f"/seer/docking/recordings.json?robot={robot_q}"
            live_script = (
                '<script>(function(){'
                'var statusUrl=' + json.dumps(status_url) + ';'
                'var streamUrl=' + json.dumps(stream_url) + ';'
                'var recordingsUrl=' + json.dumps(recordings_url) + ';'
                'var robotKey=' + json.dumps(key) + ';'
                'function txt(id,v){var e=document.getElementById(id);if(e)e.textContent=(v===null||v===undefined||v==="")?"-":String(v);}'
                'function num(v,d,s,m){if(v===null||v===undefined||v==="")return "-";var n=Number(v);if(!Number.isFinite(n))return String(v);if(m)n*=m;return n.toFixed(d)+(s||"");}'
                'function pill(v){var e=document.getElementById("dock-status");if(!e)return;var c=(v==="finished")?"success":((v==="failed"||v==="stale")?"danger":"");e.textContent="";var s=document.createElement("span");s.className="status "+c;var d=document.createElement("span");d.className="dot "+c;s.appendChild(d);s.appendChild(document.createTextNode(String(v||"idle")));e.appendChild(s);}'
                'var img=document.getElementById("seer-docking-live-preview"),poseCanvas=document.getElementById("dock-pose-canvas"),lastPose=null,lastPreviewSeq=-1,lastPreviewAdvance=Date.now(),lastReconnect=0,actionRequestAtMs=0,requestedAction="",mode3CameraPassLatched=false;'
                'function reconnectStream(force){if(!img)return;var now=Date.now();if(!force&&now-lastReconnect<800)return;lastReconnect=now;img.src=streamUrl+"&reconnect="+now;}if(window.SeerCameraSelection)window.SeerCameraSelection.onReferenceChanged=function(){reconnectStream(true);};'
                'function dockChargeCompletionLabel(dc){if(dc.error_code==="MOTOR_RECOVERY_STOP")return "모터 0x2000으로 주행 중단 · 도킹 미완료 · DO5 완료 신호 보류";if(dc.requested_dock_mode==="marker_heading_align"){if(dc.state==="failed"||dc.state==="cancelled")return "7번 도킹 실패 ["+String(dc.error_code||dc.state)+"]";if(dc.state==="success")return "✓ 7번 시작각 정렬·3번 도킹·충전 확인 완료";if(!dc.heading_alignment_verified)return "7번 · 맵 시작각 정렬 중";}if(dc.dock_mode==="marker_reapproach"){if(dc.state==="failed"||dc.state==="cancelled")return "6번 도킹 실패 ["+String(dc.error_code||dc.state)+"]";if(dc.state==="success")return "✓ 6번 1회 복귀·최종 도킹·충전 확인 완료";return "6번 · "+String(dc.stage||"접근 중")+" · 복귀 "+String(dc.reapproach_return_count||0)+"/1회";}if(dc.dock_mode==="marker_two_stage"){if(dc.state==="failed"||dc.state==="cancelled")return "5번 도킹 실패 ["+String(dc.error_code||dc.state)+"]";if(dc.state==="success")return "✓ 5번 1차·2차 정답 도킹 완료 · 현재 charging=true 확인";if(dc.two_stage_final_aligned)return "5번 2차 정답 PASS · 정지/충전 최종 확인 중";return dc.two_stage_entry_aligned?"5번 1차 완료 · DO2/충전 유지 · 2차 정렬 중":"5번 1차 핀 진입 전 정렬 중";}var base="✓ 카메라 도킹 완료 · ";if(dc.post_charge_completion_basis==="CAMERA_DZ"||dc.contact_drive_mode==="CONTINUOUS_API2010"){var seen=dc.charging_contact_seen?" · 충전 감지 이력":"";if(dc.state==="failed")return base+(dc.post_charge_push_completed?"목표 ΔZ 도달 · 현재 충전 상태 확인 실패 [":"목표 ΔZ 전진 실패 [")+String(dc.error_code||"UNKNOWN")+"]"+seen;if(dc.state==="success")return base+"목표 ΔZ 도달 · 현재 charging=true 확인";if(dc.post_charge_push_completed||dc.stage==="WAIT_CHARGING")return base+"목표 ΔZ 도달 · 현재 charging=true 확인 대기"+seen;return base+"목표 ΔZ까지 전진 중"+seen;}if(dc.state==="failed")return base+"충전 확인 실패 ["+String(dc.error_code||"UNKNOWN")+"]";if(dc.state==="success")return base+"charging=true 확인";return base+"charging=true 대기";}'
                'function updateCameraCompletion(d){if(!img)return;var mode3=d&&["marker_charge_creep","marker_pin_insert"].indexOf(String(d.marker_target_mode||""))>=0;var pass=mode3&&d.marker_target_gate&&d.marker_target_gate.ok&&d.status==="running"&&d.run_mode==="MARKER_LIVE"&&!d.emergency&&!d.blocked;if(pass)mode3CameraPassLatched=true;if(!mode3||(d.status==="failed"||d.status==="cancelled"))mode3CameraPassLatched=false;var done=!!d&&(!!d.camera_docking_completed||mode3CameraPassLatched||(d.status==="finished"&&String(d.phase||"").toUpperCase()==="DOCKED"));var mode5=d&&["marker_two_stage","marker_two_stage_final"].indexOf(String(d.marker_target_mode||""))>=0;if(mode5){mode3CameraPassLatched=false;var five=d.dock_charge||{};done=!!(five.action_id&&d.action_id&&String(five.action_id)===String(d.action_id)&&five.two_stage_final_aligned&&five.contact_final_stop_verified&&five.state!=="failed"&&five.state!=="cancelled");}var mode6=d&&String(d.marker_target_mode||"")==="marker_reapproach";if(mode6){var six=d.dock_charge||{};done=!!(six.action_id&&d.action_id&&String(six.action_id)===String(d.action_id)&&six.reapproach_return_verified&&six.contact_final_stop_verified&&six.state!=="failed"&&six.state!=="cancelled");}img.style.border=done?"4px solid #20d36a":"1px solid var(--border)";var e=document.getElementById("dock-camera-completion");if(e){e.style.display=(done||mode5||mode6)?"block":"none";if(done||mode5||mode6){var dc=d.dock_charge||{},matched=dc.action_id&&d.action_id&&String(dc.action_id)===String(d.action_id);e.textContent=matched?dockChargeCompletionLabel(dc):"✓ 카메라 도킹 완료";}}var chargeDiag=d.dock_charge||{};var diagMatched=chargeDiag.action_id&&d.action_id&&String(chargeDiag.action_id)===String(d.action_id);txt("dock-charge-diagnostics",diagMatched?((chargeDiag.stage||"-")+" · "+(chargeDiag.message||"")+" · 통신 응답 제한 "+num(chargeDiag.communication_timeout_s,0,"초")+" · 충전 경과 "+num(chargeDiag.contact_elapsed_s,1,"초")+" / "+num(chargeDiag.charging_timeout_s,0,"초")+" · 복구 "+String(chargeDiag.recovery_count||0)+"회"+(chargeDiag.last_timeout?" · 최근 통신 지연: "+chargeDiag.last_timeout:"")):"");txt("dock-marker-pnp-readout","X "+num(d.marker_cam_x_m,3," mm",1000)+" / Z "+num(d.marker_cam_z_m,3," mm",1000)+" / angle "+num(d.marker_axis_yaw_deg,2,"°")+" ("+String(d.marker_tracking_quality||d.marker_target_source||"-")+")"+(d.marker_display_held?(" · HOLD "+num(d.marker_display_age_ms,0," ms")+" (제어에 사용 안 함)"):""));}'
                'if(img){img.addEventListener("error",function(){setTimeout(reconnectStream,500);});}'
                'function poseFinite(v){return v!==null&&v!==undefined&&v!==""&&Number.isFinite(Number(v));}'
                'function hasPose(d){return !!d&&poseFinite(d.axis_distance_m)&&poseFinite(d.axis_error_m)&&poseFinite(d.yaw_error_deg);}'
                'function poseArrow(ctx,x1,y1,x2,y2,color,w){var a=Math.atan2(y2-y1,x2-x1),h=9;ctx.strokeStyle=color;ctx.fillStyle=color;ctx.lineWidth=w||2;ctx.beginPath();ctx.moveTo(x1,y1);ctx.lineTo(x2,y2);ctx.stroke();ctx.beginPath();ctx.moveTo(x2,y2);ctx.lineTo(x2-h*Math.cos(a-Math.PI/6),y2-h*Math.sin(a-Math.PI/6));ctx.lineTo(x2-h*Math.cos(a+Math.PI/6),y2-h*Math.sin(a+Math.PI/6));ctx.closePath();ctx.fill();}'
                                'function drawPose(d){if(d&&hasPose(d))lastPose=d;if(!poseCanvas)return;d=lastPose||d||{};var r=poseCanvas.getBoundingClientRect(),W=Math.max(520,Math.round(r.width||760)),H=Math.max(390,Math.round(r.height||430)),pr=Math.min(2,window.devicePixelRatio||1);if(poseCanvas.width!==Math.round(W*pr)||poseCanvas.height!==Math.round(H*pr)){poseCanvas.width=Math.round(W*pr);poseCanvas.height=Math.round(H*pr);}var c=poseCanvas.getContext("2d");c.setTransform(pr,0,0,pr,0,0);c.clearRect(0,0,W,H);c.fillStyle="#111820";c.fillRect(0,0,W,H);var fx=function(v){return poseFinite(v)?Number(v):null;},x=fx(d.axis_distance_m),y=fx(d.axis_error_m),yaw=fx(d.yaw_error_deg),rawYaw=fx(d.pnp_yaw_error_deg),depth=fx(d.tag_depth_m),du=fx(d.du_error_px),ok=x!==null&&y!==null&&yaw!==null,held=!!d.tag_display_held&&!d.tag_visible;var wallX=64,cy=H*.56,right=W-42;c.strokeStyle="#e7edf5";c.lineWidth=4;c.beginPath();c.moveTo(wallX,35);c.lineTo(wallX,H-38);c.stroke();c.fillStyle="#17c96b";c.fillRect(wallX-7,cy-18,14,36);c.font="bold 14px sans-serif";c.fillStyle="#dce6f2";c.fillText("AprilTag",wallX+16,cy-28);c.strokeStyle="#2bd46e";c.lineWidth=3;c.setLineDash([10,8]);c.beginPath();c.moveTo(wallX+7,cy);c.lineTo(right,cy);c.stroke();c.setLineDash([]);c.fillStyle="#91a1b3";c.font="12px sans-serif";c.fillText("tag center normal axis / target centerline",wallX+95,cy-10);var goalX=wallX+Math.min(170,(right-wallX)*.28);c.strokeStyle="#24303c";c.lineWidth=7;c.beginPath();c.moveTo(goalX,35);c.lineTo(goalX,H-38);c.stroke();c.fillStyle="#91a1b3";c.fillText("goal standoff",goalX+9,52);if(!ok){c.fillStyle="#9baabc";c.font="15px sans-serif";c.fillText("AprilTag pose 계산 대기 중",Math.max(160,W*.43),H*.35);c.fillStyle="#657586";c.font="12px sans-serif";c.fillText("태그를 인식하면 AMR 위치/자세가 이 화면에 실시간으로 표시됩니다.",Math.max(120,W*.31),H*.42);return;}var camForward=poseFinite(d.camera_mount_x_m)?Number(d.camera_mount_x_m):.375,camLeft=poseFinite(d.camera_mount_y_m)?Number(d.camera_mount_y_m):0,camYaw=poseFinite(d.camera_mount_yaw_deg)?Number(d.camera_mount_yaw_deg):0,modelName=String(d.robot_model_name||"AMR"),maxX=Math.max(1.0,x+.55),maxY=Math.max(.38,Math.abs(y)+.28),scale=Math.min((right-wallX)/maxX,(H-100)/(2*maxY));scale=Math.max(100,Math.min(scale,350));var sx=wallX+x*scale,sy=cy-y*scale;var th=Math.PI+yaw*Math.PI/180,hx=Math.cos(th),hy=Math.sin(th),lx=-hy,ly=hx;function P(a,b){return [wallX+(x+a*hx+b*lx)*scale,cy-(y+a*hy+b*ly)*scale];}var bodyFront=poseFinite(d.chassis_head_m)?Number(d.chassis_head_m):.4791,bodyRear=poseFinite(d.chassis_tail_m)?Number(d.chassis_tail_m):.4791,bodyW=poseFinite(d.chassis_width_m)?Number(d.chassis_width_m):.593,pts=[[bodyFront,bodyW/2],[bodyFront,-bodyW/2],[-bodyRear,-bodyW/2],[-bodyRear,bodyW/2]],cam=P(camForward,camLeft);c.strokeStyle="#236dff";c.fillStyle="rgba(35,109,255,.20)";c.lineWidth=3;c.beginPath();for(var i=0;i<pts.length;i++){var q=P(pts[i][0],pts[i][1]);if(i===0)c.moveTo(q[0],q[1]);else c.lineTo(q[0],q[1]);}c.closePath();c.fill();c.stroke();var fa=P(bodyFront,bodyW/2),fb=P(bodyFront,-bodyW/2);c.strokeStyle="#72a6ff";c.lineWidth=4;c.beginPath();c.moveTo(fa[0],fa[1]);c.lineTo(fb[0],fb[1]);c.stroke();c.setLineDash([5,5]);c.strokeStyle="rgba(132,151,172,.38)";c.lineWidth=1.5;c.beginPath();c.arc(sx,sy,Math.max(42,bodyW*.60*scale),0,Math.PI*2);c.stroke();c.setLineDash([]);c.fillStyle="#3482ff";c.beginPath();c.arc(sx,sy,7,0,Math.PI*2);c.fill();var head=P(bodyFront+.09,0);poseArrow(c,sx,sy,head[0],head[1],"#7eaeff",3);c.fillStyle="#93b8ff";c.font="bold 11px sans-serif";c.fillText("머리 +X",Math.min(head[0]+7,W-68),head[1]-5);c.strokeStyle="#ffb316";c.lineWidth=2;c.setLineDash([6,4]);c.beginPath();c.moveTo(sx,sy);c.lineTo(cam[0],cam[1]);c.stroke();c.setLineDash([]);c.fillStyle="#ffb316";c.beginPath();c.arc(cam[0],cam[1],8,0,Math.PI*2);c.fill();c.strokeStyle="#ffd071";c.lineWidth=2;c.strokeRect(cam[0]-8,cam[1]-5,16,10);var mx=(sx+cam[0])/2,my=(sy+cam[1])/2;c.fillStyle="#ffc85c";c.font="bold 11px sans-serif";c.fillText("camera +X "+camForward.toFixed(3)+" m",Math.max(wallX+10,mx-65),my-8);c.fillStyle="#d9b56d";c.font="11px sans-serif";c.fillText("RealSense",cam[0]+10,cam[1]-8);var cth=camYaw*Math.PI/180,cfx=Math.cos(cth),cfy=Math.sin(cth),clx=-cfy,cly=cfx,camDir=P(camForward+.12*cfx,camLeft+.12*cfy);c.strokeStyle="#ffd071";c.lineWidth=2;c.beginPath();c.moveTo(cam[0],cam[1]);c.lineTo(camDir[0],camDir[1]);c.stroke();var fovLen=Math.max(.22,Math.min(.42,Math.max(.10,x-camForward)*.55)),fovSpread=.13,cf1=P(camForward+fovLen*cfx+fovSpread*clx,camLeft+fovLen*cfy+fovSpread*cly),cf2=P(camForward+fovLen*cfx-fovSpread*clx,camLeft+fovLen*cfy-fovSpread*cly);c.strokeStyle="rgba(213,143,20,.55)";c.lineWidth=1.5;c.beginPath();c.moveTo(cam[0],cam[1]);c.lineTo(cf1[0],cf1[1]);c.moveTo(cam[0],cam[1]);c.lineTo(cf2[0],cf2[1]);c.stroke();c.strokeStyle="#ff394f";c.lineWidth=3;c.setLineDash([6,5]);c.beginPath();c.moveTo(sx,cy);c.lineTo(sx,sy);c.stroke();c.setLineDash([]);c.fillStyle="#ff5365";c.font="bold 12px sans-serif";c.fillText("rotation-center axis error "+Math.abs(y*1000).toFixed(1)+" mm",Math.min(sx+12,W-245),(sy+cy)/2-5);c.fillStyle="#c7d2df";c.font="bold 14px sans-serif";c.fillText(modelName,Math.min(sx+12,W-160),sy-4);c.font="12px sans-serif";c.fillStyle="#9fb0c3";c.fillText("rotation center",sx+12,sy+15);c.fillText("tag depth="+(depth!==null?depth.toFixed(3):"-")+" m",Math.max(wallX+85,cam[0]-30),cam[1]+23);c.fillStyle=held?"#ffb45b":"#70e1b1";c.font="bold 13px sans-serif";c.fillText((held?"HOLD":"LIVE")+"  X="+x.toFixed(3)+"m  Y="+(y*1000).toFixed(1)+"mm  Yaw="+yaw.toFixed(2)+"°",W-355,24);if(rawYaw!==null){c.fillStyle="#73879b";c.font="11px sans-serif";c.fillText("PnP yaw "+rawYaw.toFixed(2)+"°",W-155,43);}if(du!==null){c.fillStyle="#9fb0c3";c.font="12px sans-serif";c.fillText("DU "+du.toFixed(1)+" px",W-105,60);}var box=fx(d.blocked_obstacle_x_m),boy=fx(d.blocked_obstacle_y_m),boz=String(d.blocked_obstacle_zone||"");if(box!==null&&boy!==null&&(d.blocked||d.narrow_escape_active)){var bp=P(box,boy);c.strokeStyle="#ff334c";c.fillStyle="rgba(255,51,76,.22)";c.lineWidth=3;c.beginPath();c.arc(bp[0],bp[1],12,0,Math.PI*2);c.fill();c.stroke();c.beginPath();c.moveTo(bp[0]-8,bp[1]-8);c.lineTo(bp[0]+8,bp[1]+8);c.moveTo(bp[0]+8,bp[1]-8);c.lineTo(bp[0]-8,bp[1]+8);c.stroke();c.fillStyle="#ff6678";c.font="bold 12px sans-serif";c.fillText("BLOCK "+(boz||"obstacle"),Math.max(wallX+10,Math.min(bp[0]+14,W-170)),Math.max(28,bp[1]-10));}if(d.narrow_escape_active){c.fillStyle="#ffbf66";c.font="bold 12px sans-serif";c.fillText("NARROW ESCAPE · forward room",wallX+16,H-52);}c.strokeStyle="#506173";c.lineWidth=1;c.beginPath();c.moveTo(wallX+5,H-22);c.lineTo(sx,H-22);c.stroke();poseArrow(c,wallX+18,H-22,sx,H-22,"#506173",1);c.fillStyle="#91a1b3";c.fillText("tag → AMR rotation center  X="+x.toFixed(3)+" m",Math.max(wallX+20,(wallX+sx)/2-100),H-29);}'
'function update(d){txt("dock-recording-error",d.recording_error||"-");if(window.SeerCameraSelection)window.SeerCameraSelection.update(d);updateCameraCompletion(d);var cp=d.marker_target_capture||{},mt=d.marker_display_gate||d.marker_target_gate||{},hold=!!d.marker_display_held,holdLabel=hold?(" [마지막 유효 PnP · "+num(d.marker_display_age_ms,0," ms 전")+" · 제어 정지/재측정 대기]"):"";txt("dock-marker-capture",cp.samples?("PnP 정답 후보 "+cp.samples+"프레임 · X변동폭 "+num(cp.spread_x_mm,2,"mm")+" · Z변동폭 "+num(cp.spread_z_mm,2,"mm")+" · 각도변동폭 "+num(cp.spread_yaw_deg,2,"°")+" · "+(cp.stable?"저장 가능":"안정 대기")):"PREVIEW에서 정답 후보 수집 중");txt("dock-marker-comparison",mt.enabled?("정답 X="+num((d.marker_target_saved||{}).x_m,2,"mm",1000)+" / 현재 X="+num(d.marker_cam_x_m,2,"mm",1000)+" / ΔX="+num(mt.dx_mm,3,"mm")+" · 정답 Z="+num((d.marker_target_saved||{}).z_m,2,"mm",1000)+" / 현재 Z="+num(d.marker_cam_z_m,2,"mm",1000)+" / ΔZ="+num(mt.dz_mm,3,"mm")+" · 정답 각도="+num((d.marker_target_saved||{}).yaw_deg,2,"°")+" / 현재 각도="+num(d.marker_axis_yaw_deg,2,"°")+" / Δ각도="+num(mt.dyaw_deg,3,"°")):"정답 마커 미등록");txt("dock-marker-stability",d.marker_filter_state?"PnP steering filter: "+String(d.marker_filter_state)+" · X범위 "+num(d.marker_filter_spread_x_mm,2,"mm")+" · Z범위 "+num(d.marker_filter_spread_z_mm,2,"mm")+" · 각도범위 "+num(d.marker_filter_spread_yaw_deg,2,"°"):"-");txt("dock-marker-steering",d.marker_target_enabled?("X 조향 "+num(d.marker_steer_x_component_rps,4," rad/s")+" · 각도 조향 "+num(d.marker_steer_yaw_component_rps,4," rad/s")+" · 조향부호 X="+String(d.marker_steer_x_sign??"-")+"/각도="+String(d.marker_steer_yaw_sign??"-")+" (실주행 방향 확인 예정) · 근접 우선 "+String(d.marker_near_steering_priority||"자동")+" · 각도 히스테리시스 "+(d.marker_yaw_hysteresis_active?"ON":"OFF")+" · 악화 감시 "+String(d.marker_near_conflict_guard||"-")+" · X추세 "+String(d.marker_steer_direction_check||"-")):"-");txt("dock-marker-errors",mt.enabled?("허용 X±"+num(mt.x_tolerance_mm,2,"mm")+" / Z±"+num(mt.z_tolerance_mm,2,"mm")+" / 각도±"+num(mt.yaw_tolerance_deg,2,"°")+" · 저장값 대비 ΔX="+num(mt.dx_mm,3,"mm")+" · ΔZ="+num(mt.dz_mm,3,"mm")+" · Δyaw="+num(mt.dyaw_deg,3,"°")+(d.marker_roi_estimate_valid&&!d.marker_tracking_frame_valid?(" · ROI 대략 ΔX="+num(d.marker_roi_approx_dx_mm,2,"mm")+" ΔZ="+num(d.marker_roi_approx_dz_mm,2,"mm")+" (각도/제어/PASS 불가)"):"")+" · "+(hold?"HOLD · 마지막 값 (PASS 불가)":mt.ok?"PASS":mt.reason==="COARSE_ANGLE_UNRELIABLE"?"원거리 PnP · 각도 잠정 / 접근 가능 · 완료 판정 불가":"미충족 / 센서 확인")):"저장된 정답 게이트 없음");var updatedMs=Number(d&&d.updated_at||0)*1000;if(actionRequestAtMs&&updatedMs&&updatedMs+250<actionRequestAtMs)return;if(actionRequestAtMs&&updatedMs>=actionRequestAtMs-250)actionRequestAtMs=0;pill(d.status);txt("dock-mode",d.run_mode||"-");txt("dock-phase",d.phase||"-");txt("dock-age",num(d.age_sec,1,"s 전"));txt("dock-message",d.message||"");txt("dock-verify","CENTER="+(d.centerline_verified?"LOCKED":"-")+" · YAW="+num(d.yaw_hold_elapsed_s,1,"s")+"/"+num(d.yaw_hold_required_s,1,"s"));txt("dock-straight-latch",d.straight_axis_latched?"LOCKED":"-");txt("dock-axis-freeze-state",d.axis_lock_state?"LOCKED / FROZEN":"ACQUIRING");txt("dock-camera-yaw-state",d.camera_yaw_align_active?"ACTIVE":"-");txt("dock-entry-gate",d.entry_gate_enabled===false?"OFF":("target="+num(d.entry_gate_wall_distance_m,2," m")+" · "+(d.entry_gate_reached?"REACHED":"OUTSIDE")));txt("dock-straight-lock-state",d.straight_lock_state?"LOCKED · w=0":"-");txt("dock-tag",d.tag_visible?(d.tag_control_valid?"TRACKING / CTRL OK":"TRACKING / CTRL REJECT"):(d.tag_display_held?("HOLD "+num(d.tag_display_age_ms,0," ms")):"-"));txt("dock-axis-lock",d.axis_pose_locked?"LOCKED":"-");txt("dock-axis-distance",num(d.axis_distance_m,3," m"));txt("dock-axis-error",num(d.axis_error_m,3," mm",1000));txt("dock-yaw",num(d.yaw_error_deg,2,"°"));txt("dock-du",num(d.du_error_px,1," px"));txt("dock-pose-source-table",d.display_pose_source||d.pose_measurement_source||"-");txt("dock-pose-quality","conf="+num(d.pose_measurement_confidence,2,"")+" · plane="+num(d.wall_plane_rms_mm,2," mm")+" · yaw σ="+num(d.pose_yaw_sigma_deg,2,"°"));txt("dock-seer-loc","x="+num(d.seer_map_x_m,3," m")+" · y="+num(d.seer_map_y_m,3," m")+" · yaw="+num(d.seer_map_yaw_deg,2,"°"));txt("dock-seer-loc-score",num(d.seer_localization_score,2,""));txt("dock-manual-stage",d.manual_stage||"-");txt("dock-world-axis",(d.world_axis_locked?"LOCKED":"ACQUIRING")+" · "+String(d.world_axis_lock_source||"-"));txt("dock-world-axis-samples",String(d.world_axis_lock_samples||0)+" / "+String(d.world_axis_lock_required_samples||0));txt("dock-cont-axis",String(d.continuous_axis_status||"-")+" · Δ="+num(d.continuous_axis_candidate_delta_mm,2," mm")+" / "+num(d.continuous_axis_candidate_yaw_delta_deg,2,"°"));txt("dock-cont-axis-freeze",(d.continuous_axis_frozen?"FROZEN":"TRACKING")+" · RC→wall "+num(d.continuous_axis_freeze_wall_distance_m,2," m"));txt("dock-straight-source",d.straight_heading_source||"-");txt("dock-straight-heading",num(d.straight_target_heading_deg,3,"°")+" / "+num(d.straight_current_heading_deg,3,"°"));txt("dock-straight-error",num(d.straight_heading_error_deg,3,"°"));txt("dock-straight-cross",num(d.straight_cross_track_m,1," mm",1000));txt("dock-straight-camera",d.straight_camera_steering===false?"OFF":"-");txt("dock-lidar-wall","dist="+num(d.lidar_wall_distance_m,3," m")+" · rms="+num(d.lidar_wall_rms_mm,1," mm"));txt("dock-lidar-stream","pts="+String(d.laser_point_count||0)+" · age="+num(d.laser_age_ms,0," ms")+" · "+String(d.laser_source||"-")+((d.laser_schema&&d.laser_schema!=="-")?("/"+d.laser_schema):"")+(d.laser_last_error?(" · "+d.laser_last_error):""));txt("dock-lidar-param","laserStep="+String((d.laser_step_param===null||d.laser_step_param===undefined)?"-":d.laser_step_param)+" · attempts="+((d.laser_attempts||[]).join("→")||"-"));txt("dock-lidar-diag",((d.laser_diagnostics||[]).slice(-3).join(" | ")||"-"));txt("dock-imu-attitude","yaw="+num(d.imu_yaw_deg,2,"°")+" · roll="+num(d.imu_roll_deg,2,"°")+" · pitch="+num(d.imu_pitch_deg,2,"°")+(d.imu_last_error?(" · "+d.imu_last_error):""));txt("dock-imu-fusion","age="+num(d.imu_age_ms,0," ms")+" · ω="+num(d.imu_yaw_rate_rps,4," rad/s")+" · "+String(d.imu_yaw_fusion_source||"-")+" · fused yaw="+num(d.fusion_map_yaw_deg,2,"°"));txt("dock-depth-pose","X="+num(d.rgbd_axis_distance_m,3," m")+" · Y="+num(d.rgbd_axis_error_m,1," mm",1000));txt("dock-fusion-correction","Δpos="+num(d.fusion_innovation_position_m,1," mm",1000)+" · Δyaw="+num(d.fusion_innovation_yaw_deg,2,"°")+(d.fusion_correction_accepted?" · accepted":" · hold"));txt("dock-depth",num(d.tag_depth_m,3," m"));txt("dock-final-wall",num(d.final_base_wall_distance_m,3," m"));txt("dock-clearance",num(d.clearance_m,3," m"));txt("dock-wall-target",num(d.lidar_wall_distance_m,3," m")+" / "+num(d.final_base_wall_distance_m,3," m"));txt("dock-target",num(d.target_v_mps,3,"")+" / "+num(d.target_w_rps,3,""));txt("dock-sent-label",d.motion_transmitted?"SEER send v / w":"Preview applied v / w");txt("dock-sent",num(d.sent_v_mps,3,"")+" / "+num(d.sent_w_rps,3,""));txt("dock-seer",num(d.seer_vx_mps,3,"")+" / "+num(d.seer_w_rps,3,""));txt("dock-safety","blocked="+(d.blocked?1:0)+" · emergency="+(d.emergency?1:0));txt("dock-camera-hz",num(d.camera_loop_hz,1," Hz"));txt("dock-preview-fps",num(d.preview_fps_actual,1," FPS"));txt("dock-camera-profile",d.camera_profile||"-");txt("dock-camera-probe",(d.camera_probe_status||"-")+" · timeout="+num(d.camera_open_timeout_s,1," s"));txt("dock-preview-age",num(d.preview_age_ms,0," ms"));txt("dock-preview-drop",d.preview_drop_count===undefined?"0":d.preview_drop_count);txt("dock-telemetry-source",d.telemetry_source||"action-status");txt("dock-status-errors",d.status_write_error_count===undefined?"0":d.status_write_error_count);txt("dock-telemetry-read",d.telemetry_read_error||"OK");txt("dock-session",d.session_id?String(d.session_id).slice(0,12):"-");txt("dock-control-port","connected="+(d.control_connected===undefined||d.control_connected===null?"?":(d.control_connected?1:0))+" · reconnect="+(d.control_reconnect_count===undefined||d.control_reconnect_count===null?"-":d.control_reconnect_count)+" · latency="+num(d.control_latency_ms,1," ms"));txt("dock-control-probe",d.control_probe_response?JSON.stringify(d.control_probe_response):"-");txt("dock-control-error",d.control_last_error||"-");txt("dock-motion-error",d.last_motion_error||"-");txt("dock-recording",d.recording_active?"ON":(d.recording_enabled?"READY":"OFF"));txt("dock-recording-session",d.recording_session||"-");txt("dock-recording-video",String(d.recording_video_frames||0)+" frames · drop "+String(d.recording_video_drop_count||0));txt("dock-recording-log",String(d.recording_telemetry_rows||0)+" rows · drop "+String(d.recording_telemetry_drop_count||0));txt("dock-pose-x",num(d.axis_distance_m,3," m"));txt("dock-pose-y",num(d.axis_error_m,1," mm",1000));txt("dock-pose-yaw",num(d.yaw_error_deg,2,"°"));txt("dock-pose-yaw-raw","PnP "+num(d.pnp_yaw_error_deg,2,"°"));txt("dock-pose-source",d.display_pose_source||d.pose_measurement_source||"-");txt("dock-pose-source-detail",(d.pose_measurement_confidence===null||d.pose_measurement_confidence===undefined?"":"conf "+num(d.pose_measurement_confidence,2,""))+((d.wall_plane_rms_mm===null||d.wall_plane_rms_mm===undefined)?"":" · plane RMS "+num(d.wall_plane_rms_mm,2," mm"))+((d.pose_yaw_sigma_deg===null||d.pose_yaw_sigma_deg===undefined)?"":" · yaw σ "+num(d.pose_yaw_sigma_deg,2,"°")));txt("dock-camera-du-simple",num(d.camera_du_px,1," px")+" / "+num(d.camera_du_mm,1," mm"));txt("dock-camera-angle-simple",num(d.camera_angle_error_deg,2,"°"));txt("dock-rotation-du-simple",num(d.rotation_center_du_px,1," px")+" / "+num(d.rotation_center_du_mm,1," mm"));txt("dock-rotation-angle-simple",num(d.rotation_center_angle_error_deg,2,"°"));drawPose(d);var seq=Number(d.preview_seq||0);if(seq!==lastPreviewSeq){lastPreviewSeq=seq;lastPreviewAdvance=Date.now();}else if((d.status==="starting"||d.status==="running")&&Date.now()-lastPreviewAdvance>2500){reconnectStream();lastPreviewAdvance=Date.now();}}'
                'function recLink(href,label,target){var a=document.createElement("a");a.className="btn ghost";a.href=href;a.textContent=label;if(target){a.target="_blank";a.rel="noopener";}return a;}'
                'function recCell(tr,text){var td=document.createElement("td");td.textContent=(text===null||text===undefined||text==="")?"-":String(text);tr.appendChild(td);return td;}'
                'function renderRecordings(p){var b=document.getElementById("dock-recordings-body"),c=document.getElementById("dock-recordings-count");if(!b)return;var a=(p&&Array.isArray(p.entries))?p.entries:[];if(c)c.textContent="최근 기록 "+a.length+"개";b.textContent="";if(!a.length){var tr0=document.createElement("tr"),td0=document.createElement("td");td0.colSpan=7;td0.className="muted";td0.textContent="아직 저장된 LIVE 도킹 기록이 없습니다.";tr0.appendChild(td0);b.appendChild(tr0);return;}a.forEach(function(e){var tr=document.createElement("tr"),s=String(e.session||""),q=encodeURIComponent(s),rq=encodeURIComponent(robotKey);recCell(tr,e.started||"-");var tdS=document.createElement("td"),code=document.createElement("code");code.textContent=s;tdS.appendChild(code);tr.appendChild(tdS);recCell(tr,(e.dock_mode==="marker"?"정답 마커":"기존 방식")+" · "+(e.status||"recording")+" / "+(e.phase||"-"));recCell(tr,e.duration||"-");var tdV=recCell(tr,String(e.video_frames||0)+" frames · drop "+String(e.video_drop_count||0));var smV=document.createElement("small");smV.className="muted";smV.textContent=" · "+(e.video_size_text||"-");tdV.appendChild(smV);var tdC=recCell(tr,String(e.telemetry_rows||0)+" rows");var smC=document.createElement("small");smC.className="muted";smC.textContent=" · "+(e.csv_size_text||"-");tdC.appendChild(smC);var tdA=document.createElement("td"),wrap=document.createElement("div");wrap.style.display="flex";wrap.style.gap="6px";wrap.style.flexWrap="wrap";if(e.video_exists){wrap.appendChild(recLink("/seer/docking/replay?robot="+rq+"&session="+q,"재생",true));wrap.appendChild(recLink("/seer/docking/recording/file?robot="+rq+"&session="+q+"&name=camera_commands.avi","AVI",false));}if(e.csv_exists)wrap.appendChild(recLink("/seer/docking/recording/file?robot="+rq+"&session="+q+"&name=telemetry.csv","CSV",false));if(e.final_pose_exists)wrap.appendChild(recLink("/seer/docking/recording/file?robot="+rq+"&session="+q+"&name=final_pose.csv","최종 오차 CSV",false));wrap.appendChild(recLink("/seer/docking/recording/file?robot="+rq+"&session="+q+"&name=session.json","JSON",false));tdA.appendChild(wrap);tr.appendChild(tdA);b.appendChild(tr);});}'
                'function pollRecordings(){fetch(recordingsUrl+"&_t="+Date.now(),{cache:"no-store",credentials:"same-origin"}).then(function(r){return r.ok?r.json():Promise.reject();}).then(renderRecordings).catch(function(){});}'
                'var pollRequested=0,pollApplied=0;function poll(){var request=++pollRequested;fetch(statusUrl+"&_t="+Date.now(),{cache:"no-store",credentials:"same-origin"}).then(function(r){return r.ok?r.json():Promise.reject();}).then(function(d){if(request>pollApplied){pollApplied=request;update(d);}}).catch(function(){});}'
                'function burstPoll(){[40,120,260,500,900,1500,2400].forEach(function(ms){setTimeout(poll,ms);});}'
                'function submitDockAction(form){var fd=new FormData(form),action=String(fd.get("action_type")||""),btn=form.querySelector("button[type=submit]");requestedAction=action;actionRequestAtMs=Date.now();mode3CameraPassLatched=false;lastPreviewSeq=-1;lastPreviewAdvance=Date.now();pill("starting");txt("dock-mode",action==="seerCameraDock"?(String(fd.get("dock_mode")||"classic")==="marker"?"MARKER LIVE":"CLASSIC LIVE"):"PREVIEW");txt("dock-phase","REQUESTING");txt("dock-message",action==="seerCameraDock"?"LIVE 도킹 요청 전송 중 · 기존 자세를 유지하면서 새 카메라 세션을 연결합니다":"미리보기 요청 전송 중 · 기존 자세를 유지하면서 새 카메라 세션을 연결합니다");if(lastPose)drawPose(lastPose);reconnectStream();burstPoll();if(btn)btn.disabled=true;var ready=action==="seerCameraDockPreview"&&window.SeerCameraSelection?window.SeerCameraSelection.beforePreview():Promise.resolve();return ready.then(function(){return fetch(form.action,{method:"POST",body:new URLSearchParams(fd),headers:{"Content-Type":"application/x-www-form-urlencoded;charset=UTF-8"},credentials:"same-origin",cache:"no-store"});}).then(function(r){var u=new URL(r.url,window.location.href),err=u.searchParams.get("err"),msg=u.searchParams.get("msg");if(err){actionRequestAtMs=0;pill("failed");txt("dock-phase","REQUEST_FAILED");txt("dock-message",err);}else if(msg){txt("dock-message",msg);}burstPoll();setTimeout(reconnectStream,120);}).catch(function(e){actionRequestAtMs=0;pill("failed");txt("dock-phase","REQUEST_FAILED");txt("dock-message","도킹 요청 전송 실패: "+String(e));}).finally(function(){if(btn)btn.disabled=false;});}'
                'document.querySelectorAll("form[data-dock-cancel]").forEach(function(form){form.addEventListener("submit",function(ev){ev.preventDefault();var btn=form.querySelector("button[type=submit]");if(btn)btn.disabled=true;requestedAction="seerCancelActiveAction";actionRequestAtMs=0;pill("stopping");txt("dock-phase","CANCELLING");txt("dock-message","중지 요청 전송 중 · 모션 취소 및 API 2000 정지 대기");var fd=new FormData(form);fetch(form.action,{method:"POST",body:new URLSearchParams(fd),headers:{"Content-Type":"application/x-www-form-urlencoded;charset=UTF-8"},credentials:"same-origin",cache:"no-store",redirect:"follow"}).then(function(r){if(!r.ok)throw new Error("HTTP "+r.status);var u=new URL(r.url,window.location.href),err=u.searchParams.get("err");if(err)throw new Error(err);txt("dock-message","도킹 취소 요청 접수 · 정지 확인 중");burstPoll();}).catch(function(e){txt("dock-message","중지 요청 실패: "+String(e));pill("failed");}).finally(function(){if(btn)btn.disabled=false;});});});'
                'document.querySelectorAll("form[data-dock-async]").forEach(function(form){form.addEventListener("submit",function(ev){ev.preventDefault();submitDockAction(form);});});'
                'setInterval(poll,100);poll();setInterval(pollRecordings,1000);pollRecordings();'
                'window.addEventListener("resize",function(){if(lastPose)drawPose(lastPose);});drawPose({});'
                'if(img){img.onerror=function(){setTimeout(reconnectStream,300);};}'
                '})();</script>'
            )
            camera_output = render.page(
                "Camera Docking",
                body + selection_script + live_script,
                current="/camera",
                brand_title=f"SEER Camera Docking · {_seer_nickname_ip_label(spec)}",
            )
            return _decorate_seer_selected_robot_nav(render, camera_output, spec)

        def dispatch_get(web, handler):
            import urllib.parse

            split = urllib.parse.urlsplit(handler.path)
            path = split.path

            if path == '/seer/motor-recovery/status':
                key = str(handler._query().get('robot', '') or '')
                if key not in web._specs or getattr(web._specs[key], 'manufacturer', '') != 'seer':
                    handler._json(404, dict(ok=False, error='unknown SEER AMR'))
                    return
                status_path, _ = _docking_runtime_paths(web, key)
                if status_path is None:
                    handler._json(400, dict(ok=False, error='AMR runtime 없음'))
                    return
                snapshot = read_controller_status_cache(Path(status_path).with_name('seer-controller-status.json')) or {}
                recovery = snapshot.get('motor_fault_recovery', {}) or {}
                active = recovery.get('state') in {'STOPPING','RECOVERY_DELAY','DISABLING','CLEARING_FAULT','ENABLING','VERIFYING','ATTEMPT_FAILED','RETRY_CHECK','RETRY_WAIT','WAIT_DRIVER_FEEDBACK','PULSE_PRECHECK','SOFT_ESTOP_ON','SOFT_ESTOP_HOLD','SOFT_ESTOP_OFF','PULSE_VERIFY','PULSE_RETRY_WAIT'}
                age = time.time()-float(snapshot.get('updated_at', 0.) or 0.)
                handler._json(200, dict(ok=True, recovery=recovery, safety_inputs=snapshot.get('safety_inputs',{}),
                    active=active and 0 <= age <= 5., stale=not 0 <= age <= 5.))
                return

            sql_bridge = getattr(web, "_seer_sql_bridge", None)
            if path == "/mqtt":
                handler._html(200, mqtt_page(web, handler._query()))
                return
            if path == "/sql":
                handler._html(200, sql_page(web, handler._query()))
                return
            if path == "/sql/status.json":
                status = sql_bridge.status() if sql_bridge is not None else {}
                handler._json(200, {
                    "enabled": bool(status.get("enabled", False)),
                    "connected": bool(status.get("connected", False)),
                })
                return
            if path == "/sql/live.json":
                status = sql_bridge.status() if sql_bridge is not None else {}
                rows = [dict(status.get("row", {}) or {})] if status.get("row") else []
                if not rows and sql_bridge is not None and status.get("connected"):
                    try:
                        rows = sql_bridge.fetch_rows(limit=1)
                    except Exception:
                        rows = []
                def _json_value(value):
                    if value is None or isinstance(value, (str, int, float, bool)):
                        return value
                    try:
                        return float(value)
                    except (TypeError, ValueError):
                        return str(value)
                safe_rows = [
                    {str(k): _json_value(v) for k, v in dict(row).items()}
                    for row in rows
                ]
                handler._json(200, {
                    "enabled": bool(status.get("enabled", False)),
                    "connected": bool(status.get("connected", False)),
                    "rows": safe_rows,
                    "active": dict(status.get("active", {}) or {}),
                    "ignored_command_target": str(status.get("ignored_command_target", "") or ""),
                    "command_failure": dict(status.get("command_failure", {}) or {}),
                    "failed_dock_command": dict(status.get("failed_dock_command", {}) or {}),
                    "last_command_failure": dict(status.get("last_command_failure", {}) or {}),
                    "last_received_row": dict(status.get("last_received_row", {}) or {}),
                    "auto_dock_sync": dict(status.get('auto_dock_sync',{}) or {}),
                    "events": list(status.get("events", ()) or ()),
                    "last_cycle_at": float(status.get("last_cycle_at", 0.0) or 0.0),
                    "time": time.time(),
                })
                return

            # Upstream Adapter routing compares path keys literally and does not
            # URL-decode them. Normalize old/cached percent-encoded SEER keys.
            parts = path.strip('/').split('/')
            if len(parts) >= 2 and parts[0] == 'adapter':
                decoded_key = urllib.parse.unquote(parts[1])
                decoded_spec = web._specs.get(decoded_key)
                if (
                    decoded_key != parts[1]
                    and decoded_spec is not None
                    and getattr(decoded_spec, 'manufacturer', '') == 'seer'
                ):
                    canonical_path = '/adapter/' + urllib.parse.quote(decoded_key, safe=':')
                    if len(parts) > 2:
                        canonical_path += '/' + '/'.join(parts[2:])
                    target = canonical_path + (('?' + split.query) if split.query else '')
                    handler._redirect(target)
                    return

            if path == "/actions":
                query = handler._query()
                selected_key = str(query.get("robot", "") or "").strip()
                selected_spec = web._specs.get(selected_key) if selected_key else None
                if selected_spec is not None and getattr(selected_spec, "manufacturer", "") == "seer":
                    handler._redirect(
                        f"/adapter/{urllib.parse.quote(selected_spec.key, safe=':')}/actions"
                    )
                    return
            if path == "/camera":
                handler._html(200, _render_seer_camera_docking_page(web, handler._query()))
                return
            if path == "/seer/docking/status.json":
                query = handler._query()
                key = str(query.get("robot", "") or "").strip()
                spec = web._specs.get(key)
                if spec is None or getattr(spec, "manufacturer", "") != "seer":
                    handler._json(404, {"error": "unknown SEER AMR"})
                    return
                status, _preview_path = _read_camera_docking_status(web, key)
                controller_path = (_SEER_MAP_VIEWS.get(key) or {}).get("controller_status_path")
                controller = read_controller_status_cache(controller_path) if controller_path is not None else None
                if isinstance(controller, Mapping):
                    status["dock_charge"] = controller.get("dock_charge", {})
                    status["charging"] = controller.get("charging")
                handler._json(200, status)
                return
            if path == "/seer/docking/calibration/status.json":
                query = handler._query()
                key = str(query.get("robot", "") or "").strip()
                spec = web._specs.get(key)
                if spec is None or getattr(spec, "manufacturer", "") != "seer":
                    handler._json(404, {"ok": False, "error": "unknown SEER AMR"})
                    return
                handler._json(200, _calibration_status_payload(web, key))
                return
            if path == "/seer/docking/calibration/frame.json":
                query = handler._query()
                key = str(query.get("robot", "") or "").strip()
                spec = web._specs.get(key)
                if spec is None or getattr(spec, "manufacturer", "") != "seer":
                    handler._json(404, {"ok": False, "error": "unknown SEER AMR"})
                    return
                payload = _calibration_frame_payload(web, key)
                handler._json(200 if payload.get("ok") else 409, payload)
                return
            if path == "/seer/docking/calibration/backup.json":
                query = handler._query()
                key = str(query.get("robot", "") or "").strip()
                spec = web._specs.get(key)
                if spec is None or getattr(spec, "manufacturer", "") != "seer":
                    handler._json(404, {"ok": False, "error": "unknown SEER AMR"})
                    return
                binding_error = _seer_binding_error(web, key)
                if binding_error:
                    handler._json(409, {"ok": False, "error": binding_error})
                    return
                try:
                    backup = _calibration_backup_payload(web, key)
                except (OSError, ValueError, json.JSONDecodeError) as exc:
                    handler._json(409, {"ok": False, "error": f"캘리브레이션 백업 생성 실패: {exc}"})
                    return
                handler._json(200, {"ok": True, "backup": backup})
                return
            if path == "/seer/docking/recordings.json":
                query = handler._query()
                key = str(query.get("robot", "") or "").strip()
                spec = web._specs.get(key)
                if spec is None or getattr(spec, "manufacturer", "") != "seer":
                    handler._json(404, {"error": "unknown SEER AMR"})
                    return
                result = []
                for entry in _docking_recording_entries(web, key, limit=12):
                    meta = entry.get("meta", {}) if isinstance(entry.get("meta", {}), Mapping) else {}
                    started = str(meta.get("started_at_iso", "-") or "-")
                    if "T" in started:
                        started = started.replace("T", " ")[:23]
                    duration_raw = meta.get("duration_s")
                    try:
                        duration = f"{float(duration_raw):.1f}s" if duration_raw is not None else "-"
                    except (TypeError, ValueError):
                        duration = "-"
                    result.append({
                        "session": str(entry.get("session", "") or ""),
                        "started": started,
                        "status": str(meta.get("status", "recording") or "recording"),
                        "phase": str(meta.get("phase", "-") or "-"),
                        "dock_mode": str(meta.get("dock_mode", "classic") or "classic"),
                        "duration": duration,
                        "video_exists": bool(entry.get("video_exists")),
                        "csv_exists": bool(entry.get("csv_exists")),
                        "final_pose_exists": bool(entry.get('final_pose_exists')),
                        "video_frames": int(meta.get("video_frames", 0) or 0),
                        "video_drop_count": int(meta.get("video_drop_count", 0) or 0),
                        "telemetry_rows": int(meta.get("telemetry_rows", 0) or 0),
                        "video_size_text": _docking_human_bytes(entry.get("video_size", 0)),
                        "csv_size_text": _docking_human_bytes(entry.get("csv_size", 0)),
                    })
                handler._json(200, {"entries": result})
                return
            if path == "/seer/docking/replay":
                query = handler._query()
                key = str(query.get("robot", "") or "").strip()
                session_name = str(query.get("session", "") or "").strip()
                spec = web._specs.get(key)
                folder = _safe_docking_recording_dir(web, key, session_name) if spec is not None and getattr(spec, "manufacturer", "") == "seer" else None
                if folder is None or not (folder / "camera_commands.avi").is_file():
                    handler._html(404, render.page("Docking Replay", '<div class="section"><h2>Docking Replay</h2><p>기록 영상을 찾을 수 없습니다.</p></div>', current="/camera"))
                    return
                try:
                    meta = read_json_snapshot(folder / "session.json", retries=2, retry_delay_s=0.001)
                except (OSError, TimeoutError, ValueError, json.JSONDecodeError):
                    meta = {}
                if not isinstance(meta, dict):
                    meta = {}
                robot_q = urllib.parse.quote(key, safe=":")
                session_q = urllib.parse.quote(session_name, safe="")
                stream_q = f"/seer/docking/recording/stream.mjpg?robot={robot_q}&session={session_q}&v={int(time.time()*1000)}"
                csv_q = f"/seer/docking/recording/file?robot={robot_q}&session={session_q}&name=telemetry.csv"
                avi_q = f"/seer/docking/recording/file?robot={robot_q}&session={session_q}&name=camera_commands.avi"
                body = (
                    '<div class="section"><div style="display:flex;justify-content:space-between;gap:10px;align-items:center;flex-wrap:wrap">'
                    f'<div><h2 style="margin:0">Docking Replay</h2><p class="muted"><code>{render.esc(session_name)}</code> · {render.esc(str(meta.get("status", "-") or "-"))} / {render.esc(str(meta.get("phase", "-") or "-"))}</p></div>'
                    f'<a class="btn ghost" href="/camera?robot={robot_q}">Camera Docking으로 돌아가기</a></div></div>'
                    '<div class="section"><h3>기록 영상 + 명령</h3>'
                    f'<img src="{render.esc(stream_q)}" alt="recorded docking replay" style="display:block;width:100%;max-width:1800px;height:auto;background:#111;border:1px solid var(--border);border-radius:12px">'
                    '<p class="muted">영상 아래 REC 밴드에 phase, 태그 pose, target/sent v·w, 좌/우 모터 명령 RPM, 실제 SEER vx/w, safety가 같은 시간축으로 기록되어 있습니다.</p>'
                    f'<div style="display:flex;gap:8px;flex-wrap:wrap"><a class="btn" href="{render.esc(csv_q)}">Telemetry CSV</a><a class="btn ghost" href="{render.esc(avi_q)}">AVI 원본</a></div></div>'
                )
                handler._html(200, render.page("Docking Replay", body, current="/camera", brand_title=f"SEER Docking Replay · {_seer_nickname_ip_label(spec)}"))
                return
            if path == "/seer/docking/recording/stream.mjpg":
                query = handler._query()
                key = str(query.get("robot", "") or "").strip()
                session_name = str(query.get("session", "") or "").strip()
                spec = web._specs.get(key)
                folder = _safe_docking_recording_dir(web, key, session_name) if spec is not None and getattr(spec, "manufacturer", "") == "seer" else None
                video_path = None if folder is None else folder / "camera_commands.avi"
                if video_path is None or not video_path.is_file():
                    handler.send_response(404); handler.send_header("Content-Length", "0"); handler.end_headers(); return
                try:
                    import cv2
                    cap = cv2.VideoCapture(str(video_path))
                    if not cap.isOpened():
                        cap.release(); handler.send_response(500); handler.send_header("Content-Length", "0"); handler.end_headers(); return
                    fps = float(cap.get(cv2.CAP_PROP_FPS) or 10.0)
                    fps = max(1.0, min(30.0, fps if fps > 0 else 10.0))
                    interval = 1.0 / fps
                    boundary = b"seerrecord"
                    handler.send_response(200)
                    handler.send_header("Content-Type", "multipart/x-mixed-replace; boundary=seerrecord")
                    handler.send_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0")
                    handler.send_header("Connection", "close")
                    handler.end_headers()
                    next_frame_at = time.monotonic()
                    while True:
                        ok, frame = cap.read()
                        if not ok:
                            break
                        ok_jpg, encoded = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
                        if not ok_jpg:
                            continue
                        data = encoded.tobytes()
                        handler.wfile.write(b"--" + boundary + b"\r\n")
                        handler.wfile.write(b"Content-Type: image/jpeg\r\n")
                        handler.wfile.write(f"Content-Length: {len(data)}\r\n\r\n".encode("ascii"))
                        handler.wfile.write(data); handler.wfile.write(b"\r\n"); handler.wfile.flush()
                        next_frame_at += interval
                        delay = next_frame_at - time.monotonic()
                        if delay > 0:
                            time.sleep(delay)
                    cap.release()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    try:
                        cap.release()
                    except Exception:
                        pass
                return
            if path == "/seer/docking/recording/file":
                query = handler._query()
                key = str(query.get("robot", "") or "").strip()
                session_name = str(query.get("session", "") or "").strip()
                name = str(query.get("name", "") or "").strip()
                spec = web._specs.get(key)
                folder = _safe_docking_recording_dir(web, key, session_name) if spec is not None and getattr(spec, "manufacturer", "") == "seer" else None
                allowed = {"camera_commands.avi": "video/x-msvideo", "telemetry.csv": "text/csv; charset=utf-8",
                           "final_pose.csv": "text/csv; charset=utf-8", "session.json": "application/json; charset=utf-8"}
                file_path = None if folder is None or name not in allowed else folder / name
                if file_path is None or not file_path.is_file():
                    handler.send_response(404); handler.send_header("Content-Length", "0"); handler.end_headers(); return
                try:
                    size = int(file_path.stat().st_size)
                    handler.send_response(200)
                    handler.send_header("Content-Type", allowed[name])
                    handler.send_header("Content-Length", str(size))
                    handler.send_header("Content-Disposition", f'attachment; filename="{name}"')
                    handler.send_header("Cache-Control", "no-store")
                    handler.end_headers()
                    with file_path.open("rb") as src:
                        shutil.copyfileobj(src, handler.wfile, length=1024 * 1024)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                return
            if path == "/seer/docking/stream.mjpg":
                query = handler._query()
                key = str(query.get("robot", "") or "").strip()
                spec = web._specs.get(key)
                if spec is None or getattr(spec, "manufacturer", "") != "seer":
                    handler.send_response(404)
                    handler.send_header("Content-Length", "0")
                    handler.end_headers()
                    return
                status_path, preview_path = _docking_runtime_paths(web, key)
                if preview_path is None or status_path is None:
                    handler.send_response(404)
                    handler.send_header("Content-Length", "0")
                    handler.end_headers()
                    return
                boundary = b"seerframe"
                handler.send_response(200)
                handler.send_header("Content-Type", "multipart/x-mixed-replace; boundary=seerframe")
                handler.send_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0")
                handler.send_header("Pragma", "no-cache")
                handler.send_header("Connection", "close")
                handler.end_headers()
                # IMPORTANT: do not poll/lock status + telemetry files inside
                # the MJPEG frame loop. On Windows those are exclusive sidecar
                # locks. The old implementation grabbed both ~80 times/sec per
                # browser stream, starving the Adapter writer. The symptom was
                # exactly what the real robot showed: RGB-D kept moving while
                # action status remained CAMERA_OPEN and every telemetry cell
                # stayed '-'. Capture the run start once, then validate each
                # JPEG only by its atomic file mtime/freshness. The 250 ms status
                # endpoint is the sole reader of status/telemetry mailboxes.
                try:
                    initial_status = read_json_snapshot(status_path, retries=3, retry_delay_s=0.001)
                except (OSError, TimeoutError, ValueError, json.JSONDecodeError):
                    initial_status = {}
                stream_started_at = float(initial_status.get("started_at", initial_status.get("updated_at", time.time())) or time.time())
                last_mtime_ns = -1
                stream_opened_mono = time.monotonic()
                last_frame_seen = stream_opened_mono
                seen_any_frame = False
                first_frame_grace_s = 12.0
                stale_frame_timeout_s = 4.0
                try:
                    while True:
                        try:
                            stat = preview_path.stat()
                            mtime_ns = int(stat.st_mtime_ns)
                            frame_mtime = float(stat.st_mtime)
                            # A frame older than this Action cannot belong to the
                            # current session even if deletion of the previous
                            # JPEG lost a Windows file race.
                            if frame_mtime + 0.05 < stream_started_at or time.time() - frame_mtime > 3.0:
                                limit = stale_frame_timeout_s if seen_any_frame else first_frame_grace_s
                                if time.monotonic() - last_frame_seen > limit:
                                    return
                                time.sleep(0.02)
                                continue
                            if mtime_ns == last_mtime_ns:
                                # Do not leave a browser attached forever to a
                                # dead MJPEG response. The page watchdog will
                                # reconnect if the producer is still active.
                                limit = stale_frame_timeout_s if seen_any_frame else first_frame_grace_s
                                if time.monotonic() - last_frame_seen > limit:
                                    return
                                time.sleep(0.02)
                                continue
                            data = read_bytes_snapshot(preview_path, retries=3, retry_delay_s=0.001)
                        except (OSError, TimeoutError, ValueError, json.JSONDecodeError):
                            # If there is no fresh JPEG, end this MJPEG response
                            # instead of keeping a stale/broken stream forever.
                            # The browser watchdog reconnects and will attach as
                            # soon as the Adapter publishes a real camera frame.
                            limit = stale_frame_timeout_s if seen_any_frame else first_frame_grace_s
                            if time.monotonic() - last_frame_seen > limit:
                                return
                            time.sleep(0.02)
                            continue
                        if not data:
                            time.sleep(0.012)
                            continue
                        try:
                            last_mtime_ns = int(preview_path.stat().st_mtime_ns)
                        except OSError:
                            last_mtime_ns = mtime_ns
                        last_frame_seen = time.monotonic()
                        seen_any_frame = True
                        handler.wfile.write(b"--" + boundary + b"\r\n")
                        handler.wfile.write(b"Content-Type: image/jpeg\r\n")
                        handler.wfile.write(f"Content-Length: {len(data)}\r\n\r\n".encode("ascii"))
                        handler.wfile.write(data)
                        handler.wfile.write(b"\r\n")
                        handler.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return
            if path == "/seer/docking/preview.jpg":
                query = handler._query()
                key = str(query.get("robot", "") or "").strip()
                spec = web._specs.get(key)
                if spec is None or getattr(spec, "manufacturer", "") != "seer":
                    handler.send_response(404)
                    handler.send_header("Content-Length", "0")
                    handler.end_headers()
                    return
                status_path, preview_path = _docking_runtime_paths(web, key)
                if status_path is None or preview_path is None or not preview_path.is_file():
                    handler.send_response(404)
                    handler.send_header("Content-Length", "0")
                    handler.end_headers()
                    return
                try:
                    current_status = read_json_snapshot(status_path, retries=3, retry_delay_s=0.001)
                    started_at = float(current_status.get("started_at", current_status.get("updated_at", 0.0)) or 0.0)
                    stat = preview_path.stat()
                    frame_mtime = float(stat.st_mtime)
                    if started_at <= 0.0 or frame_mtime + 0.05 < started_at or time.time() - frame_mtime > 3.0:
                        raise FileNotFoundError("no current-session camera frame")
                    data = read_bytes_snapshot(preview_path, retries=3, retry_delay_s=0.001)
                except (OSError, TimeoutError, ValueError, json.JSONDecodeError):
                    handler.send_response(404)
                    handler.send_header("Content-Length", "0")
                    handler.end_headers()
                    return
                handler.send_response(200)
                handler.send_header("Content-Type", "image/jpeg")
                handler.send_header("Content-Length", str(len(data)))
                handler.send_header("Cache-Control", "no-store, max-age=0")
                handler.end_headers()
                handler.wfile.write(data)
                return
            if path == "/seer/amr-labels":
                labels = {
                    str(spec.key): _seer_nickname_ip_label(spec)
                    for spec in web._specs.values()
                    if getattr(spec, "manufacturer", "") == "seer"
                }
                handler._json(200, {"labels": labels})
                return
            if path == "/vda5050":
                traces = getattr(web, "_seer_vda_traces", {})
                specs = [
                    spec
                    for spec in web._specs.values()
                    if getattr(spec, "manufacturer", "") == "seer"
                ]
                query = handler._query()
                selected_key = str(query.get("robot", "") or "").strip()
                selected_spec = next(
                    (spec for spec in specs if str(spec.key) == selected_key),
                    specs[0] if specs else None,
                )
                output = render_vda5050_page(
                    render,
                    traces=traces,
                    senders=getattr(web, "_seer_vda_senders", {}),
                    specs=specs,
                    csrf=web._csrf,
                    query=query,
                )
                if selected_spec is not None:
                    output = _decorate_seer_selected_robot_nav(
                        render, output, selected_spec
                    )
                handler._html(200, output)
                return
            if path == "/recipe-builder/runtime":
                query = handler._query()
                seer_specs = [
                    spec for spec in web._specs.values() if getattr(spec, "manufacturer", "") == "seer"
                ]
                selected_key = str(query.get("robot", "") or "")
                if selected_key:
                    selected_spec = next(
                        (spec for spec in seer_specs if spec.key == selected_key),
                        seer_specs[0] if seer_specs else None,
                    )
                else:
                    running_specs = [
                        spec
                        for spec in seer_specs
                        if str(_read_builder_runtime(spec.key).get("status", "")) == "running"
                    ]
                    selected_spec = (
                        running_specs[0]
                        if len(running_specs) == 1
                        else (seer_specs[0] if seer_specs else None)
                    )
                if selected_spec is None:
                    handler._json(200, {"schema": 1, "status": "idle"})
                    return
                payload = {"schema": 1, "status": "idle"}
                candidate = _read_builder_runtime(selected_spec.key)
                if candidate:
                    payload = candidate
                try:
                    snapshot = web._monitor_snapshot(selected_spec.key)
                    paused = getattr(snapshot, "paused", None)
                    if paused is None:
                        paused = str(getattr(snapshot, "working_state", "") or "").upper() == "PAUSED"
                    payload = dict(payload)
                    payload["paused"] = bool(paused)
                except Exception:
                    payload = dict(payload)
                    payload.setdefault("paused", False)
                # BlockProgramExecutor publishes a 0.5 s heartbeat while it is
                # alive.  If the Adapter process disappeared without writing a
                # terminal state, do not leave the Builder Run button locked
                # forever on a stale ``running`` file.
                if str(payload.get("status", "")) == "running":
                    try:
                        runtime_age = max(0.0, time.time() - float(payload.get("updated_at", 0.0)))
                    except (TypeError, ValueError):
                        runtime_age = 0.0
                    if runtime_age > 5.0:
                        payload = dict(payload)
                        payload.update(
                            {
                                "status": "stopped",
                                "phase": "stale",
                                "message": "Block runtime heartbeat lost; controls unlocked",
                            }
                        )
                handler._json(200, payload)
                return
            if path == "/recipe-builder":
                query = handler._query()
                seer_specs = [
                    spec
                    for spec in web._specs.values()
                    if getattr(spec, "manufacturer", "") == "seer"
                ]
                selected_key = str(query.get("robot", "") or "")
                if selected_key:
                    selected_spec = next(
                        (spec for spec in seer_specs if spec.key == selected_key),
                        seer_specs[0] if seer_specs else None,
                    )
                else:
                    running_specs = [
                        spec
                        for spec in seer_specs
                        if str(_read_builder_runtime(spec.key).get("status", "")) == "running"
                    ]
                    selected_spec = (
                        running_specs[0]
                        if len(running_specs) == 1
                        else (seer_specs[0] if seer_specs else None)
                    )
                recipe_paths = getattr(web, "_seer_recipe_paths", {}) or {}
                recipes_path = (
                    recipe_paths.get(selected_spec.key)
                    if selected_spec is not None
                    else None
                ) or getattr(web, "_seer_recipes_path", None)
                if recipes_path is None:
                    handler._html(404, render.page("not found", "<p>선택한 SEER AMR의 recipes path를 찾을 수 없습니다.</p>"))
                    return
                map_view = (
                    _SEER_MAP_VIEWS.get(selected_spec.key, {})
                    if selected_spec is not None
                    else {}
                )
                builder_query = dict(query)
                if (
                    selected_spec is not None
                    and not str(builder_query.get("edit", "") or "").strip()
                    and not str(builder_query.get("delete", "") or "").strip()
                ):
                    runtime_state = _read_builder_runtime(selected_spec.key)
                    if str(runtime_state.get("status", "")) == "running":
                        active_recipe = str(runtime_state.get("recipe_name", "") or "").strip()
                        if active_recipe:
                            builder_query["edit"] = active_recipe
                output = render_builder_page(
                    render,
                    web._csrf,
                    builder_query,
                    Path(recipes_path),
                    map_cache_path=map_view.get("cache_path"),
                    map_snapshot=(
                        web._monitor_snapshot(selected_spec.key)
                        if selected_spec is not None
                        else None
                    ),
                    map_position_unit=map_view.get("position_unit", "mm"),
                    map_robot_key=(selected_spec.key if selected_spec is not None else ""),
                    map_robot_options=tuple(
                        (spec.key, _seer_nickname_ip_label(spec))
                        for spec in seer_specs
                    ),
                )
                if selected_spec is not None:
                    output = _decorate_seer_selected_robot_nav(
                        render, output, selected_spec
                    )
                handler._html(200, output)
                return
            if path == "/fleet-map":
                specs = [
                    spec
                    for spec in web._specs.values()
                    if getattr(spec, "manufacturer", "") == "seer"
                ]
                if len(specs) < 2:
                    handler._redirect(
                        f"/adapter/{urllib.parse.quote(specs[0].key, safe=':')}"
                        if specs
                        else "/"
                    )
                    return
                query = handler._query()
                selected_key = str(query.get("robot", "") or "")
                selected = next((spec for spec in specs if spec.key == selected_key), specs[0])
                view = _SEER_MAP_VIEWS.get(selected.key)
                snapshot = web._monitor_snapshot(selected.key)
                if view is None or snapshot is None:
                    output = render.page(
                        "SEER Fleet Map",
                        '<p class="error-notice">선택한 AMR의 지도 또는 상태가 아직 없습니다.</p>',
                        current="/fleet-map",
                    )
                    output = _decorate_seer_selected_robot_nav(
                        render, output, selected
                    )
                    handler._html(200, output)
                    return
                robot_views = []
                for spec in specs:
                    item_view = _SEER_MAP_VIEWS.get(spec.key, {})
                    robot_views.append(
                        {
                            "key": spec.key,
                            "label": _seer_nickname_ip_label(spec),
                            "snapshot": web._monitor_snapshot(spec.key),
                            "position_unit": item_view.get("position_unit", "mm"),
                            "orientation_unit": item_view.get("orientation_unit", "deg"),
                        }
                    )
                refresh = render._refresh_secs(query, 1)
                content = render_fleet_map_card(
                    view["cache_path"],
                    snapshot,
                    robot_views,
                    position_unit=view["position_unit"],
                    orientation_unit=view["orientation_unit"],
                    adapter_key=selected.key,
                    csrf_token=web._csrf,
                    active_route_path=view.get("active_route_path"),
                )
                output = render.page(
                    "SEER Fleet Map",
                    render._with_poll(content, refresh),
                    current="/fleet-map",
                    brand_title="SEER Fleet Map",
                )
                output = _decorate_seer_selected_robot_nav(
                    render, output, selected
                )
                handler._html(200, output)
                return
            if path == "/seer/charger/control-probe":
                key = str(handler._query().get("key", "") or "").strip()
                spec = web._specs.get(key)
                if spec is None or getattr(spec, "manufacturer", "") != "seer":
                    handler._json(404, {"ok": False, "error": "등록된 AMR이 아닙니다"})
                    return
                binding = (getattr(web, "_seer_member_bindings", {}) or {}).get(key, {}) or {}
                charger_ip = str(binding.get("charger_ip", "") or "").strip()
                if not charger_ip:
                    handler._json(400, {"ok": False, "error": "충전기 IP 미등록"})
                    return
                # NO control command: one TCP connect/close only.
                probe = probe_charger_control_port(charger_ip)
                handler._json(200, {"ok": True, "probe": probe})
                return
            if path == "/seer/charger/status-19106":
                key = str(handler._query().get("key", "") or "").strip()
                spec = web._specs.get(key)
                if spec is None or getattr(spec, "manufacturer", "") != "seer":
                    handler._json(404, {"ok": False, "error": "등록된 AMR이 아닙니다"})
                    return
                binding = (getattr(web, "_seer_member_bindings", {}) or {}).get(key, {}) or {}
                charger_ip = str(binding.get("charger_ip", "") or "").strip()
                if not charger_ip:
                    handler._json(400, {"ok": False, "error": "해당 AMR에 충전기 IP가 등록되지 않았습니다"})
                    return
                try:
                    status = read_charger_app_status(charger_ip)
                except (OSError, ValueError, TimeoutError) as exc:
                    handler._json(502, {"ok": False, "error":
                        "19106 AppCharger/getStatus 통신 실패: " + f"{type(exc).__name__}: {exc}"})
                    return
                # A TCP reply with ret_code!=0 is diagnostic evidence, NOT success.
                # Report it as JSON so the operator can see SEER's actual error code.
                handler._json(200, {"ok": True, "status": status,
                                    "api_success": bool(status.get("read_success")),
                                    "read_only": True})
                return
            if path == "/seer/charger/do2-state":
                key = str(handler._query().get("key", "") or "").strip()
                spec = web._specs.get(key)
                if spec is None or getattr(spec, "manufacturer", "") != "seer":
                    handler._json(404, {"ok": False, "error": "등록된 SEER AMR이 아닙니다"})
                    return
                binding = (getattr(web, "_seer_member_bindings", {}) or {}).get(key, {}) or {}
                do_id = int(binding.get("charge_do", 2))
                handler._json(200, {"ok": True, "do": _charger_do_feedback(key, do_id)})
                return
            if path == "/seer/charger/route-check":
                handler._json(200, {
                    "ok": True,
                    "build": "CHARGER_RBK16_1001_ROBOSHOP_EXACT_HEADER_20261020",
                    "manual_post": "/seer/auto-charge",
                    "source": str(Path(__file__).resolve()),
                })
                return
            if path == "/seer/auto-charge/status":
                handler._json(200, _seer_auto_charge_live_status(web))
                return
            if path == "/seer/auto-charge/log":
                query = handler._query()
                key = str(query.get("key", "") or "").strip()
                spec = web._specs.get(key)
                if spec is None or getattr(spec, "manufacturer", "") != "seer":
                    handler._json(404, {"ok": False, "error": "등록된 SEER AMR이 아닙니다"})
                    return
                status_path = (_SEER_MAP_VIEWS.get(key) or {}).get("controller_status_path")
                from tempfile import SpooledTemporaryFile
                from .charge_watch_log import write_download

                as_csv = query.get('format') == 'csv'
                name, content_type = "auto-charge.jsonl", "application/x-ndjson; charset=utf-8"
                if as_csv:
                    name, content_type = 'auto-charge-KST.csv', 'text/csv; charset=utf-8'
                with SpooledTemporaryFile(max_size=2*1024*1024) as archive:
                    try:
                        controller = (read_controller_status_cache(status_path) or {}) if status_path is not None else {}
                        result = write_download(archive, status_path, controller.get('auto_charge_watch_events') or (), as_csv=as_csv)
                    except OSError as exc:
                        handler._json(500, {"ok": False, "error": f"자동충전 로그 읽기 실패: {exc}"})
                        return
                    if result == 'EMPTY':
                        handler._json(404, {"ok": False, "error": "이 AMR의 자동충전 기록이 아직 없습니다"})
                        return
                    if result == 'INVALID':
                        handler._json(422, {"ok": False, "error": "CSV로 변환할 자동충전 기록을 읽을 수 없습니다"})
                        return
                    handler.send_response(200)
                    handler.send_header("Content-Type", content_type)
                    handler.send_header("Content-Disposition", f'attachment; filename="{name}"')
                    handler.send_header("Content-Length", str(archive.tell()))
                    handler.send_header("Cache-Control", "no-store")
                    handler.end_headers()
                    archive.seek(0)
                    shutil.copyfileobj(archive, handler.wfile)
                return
            if path == "/auto-charge":
                handler._html(
                    200,
                    _render_seer_auto_charge_page(web, render, handler._query()),
                )
                return
            if path == "/io":
                specs = [
                    spec
                    for spec in web._specs.values()
                    if getattr(spec, "manufacturer", "") == "seer"
                ]
                handler._html(
                    200,
                    _render_seer_io_page(
                        render, specs, web._csrf, handler._query()
                    ),
                )
                return
            return original_dispatch_get(web, handler)

        def _seer_binding_error(web, key: str) -> str:
            bindings = getattr(web, "_seer_member_bindings", {}) or {}
            binding = bindings.get(key)
            if not binding:
                return ""
            spec = web._specs.get(key)
            sender = getattr(web, "_seer_vda_senders", {}).get(key)
            if spec is None or sender is None:
                return "selected SEER AMR transport is unavailable"
            expected_ip = str(binding.get("vehicle_ip", "") or "")
            expected_serial = str(binding.get("serial", "") or "")
            actual_ip = str(getattr(spec, "vehicle_host", "") or "")
            actual_serial = str(getattr(spec, "serial", "") or "")
            trace_serial = str(
                getattr(getattr(getattr(sender, "trace", None), "identity", None), "serial_number", "")
                or ""
            )
            local_port = int(
                getattr(getattr(sender, "local_sender", None), "port", 0) or 0
            )
            expected_port = int(binding.get("control_ipc_port", 0) or 0)
            if actual_ip != expected_ip:
                return f"AMR IP routing mismatch: {actual_ip} != {expected_ip}"
            if actual_serial != expected_serial or trace_serial != expected_serial:
                return (
                    "VDA5050 identity routing mismatch: "
                    f"spec={actual_serial} trace={trace_serial} expected={expected_serial}"
                )
            if expected_port and local_port != expected_port:
                return f"AMR control IPC routing mismatch: {local_port} != {expected_port}"
            return ""

        def dispatch_post(web, handler, form):
            import urllib.parse

            path = urllib.parse.urlsplit(handler.path).path
            if path in ('/seer/motor-recovery/settings', '/seer/motor-recovery/run'):
                key = str(form.get('robot', '') or '')
                if key not in web._specs or getattr(web._specs[key], 'manufacturer', '') != 'seer':
                    handler._json(404, dict(ok=False, error='unknown SEER AMR'))
                    return
                token = str(form.get('csrf_token', '') or '')
                if not token or not hmac.compare_digest(token, str(web._csrf)):
                    handler._json(403, dict(ok=False, error='CSRF token mismatch'))
                    return
                binding_error = _seer_binding_error(web, key)
                if binding_error:
                    handler._json(400, dict(ok=False, error=binding_error))
                    return
                if path.endswith('/run'):
                    web._post_action(handler, key, dict(csrf_token=token, action_type='seerMotorFaultRecover'))
                    return
                try:
                    from .motor_recovery import save_settings
                    status_path, _ = _docking_runtime_paths(web, key)
                    if status_path is None:
                        raise ValueError('AMR runtime 없음')
                    value = str(form.get('enabled', '') or '').lower()
                    if value not in ('', 'on', 'off', 'true', 'false', '1', '0'):
                        raise ValueError('잘못된 자동 복구 체크값')
                    enabled = value in ('on','true','1')
                    settings = save_settings(Path(status_path).parent, robot_ip=_docking_robot_ip(web, key), enabled=enabled)
                    handler._json(200, dict(ok=True, settings=settings,
                        message='모터 자동 복구 '+('켜짐' if enabled else '꺼짐')+' 저장 완료 · Adapter 상태 갱신 때 적용됩니다'))
                except (ValueError, OSError, TypeError) as exc:
                    handler._json(400, dict(ok=False, error=str(exc)))
                return
            sql_bridge = getattr(web, "_seer_sql_bridge", None)
            if path == "/seer/mqtt-settings":
                supplied_csrf = str(form.get("csrf_token", "") or "")
                if not supplied_csrf or not hmac.compare_digest(supplied_csrf, str(web._csrf)):
                    handler._redirect("/mqtt?err=" + urllib.parse.quote("CSRF token mismatch"))
                    return
                try:
                    host = str(form.get("mqtt_host", "") or "").strip()
                    if not host:
                        raise ValueError("MQTT Host를 입력하세요")
                    port = int(str(form.get("mqtt_port", "1883") or "1883"))
                    if not 1 <= port <= 65535:
                        raise ValueError("MQTT Port는 1~65535 범위여야 합니다")
                    operation = str(form.get("operation", "save") or "save").strip().lower()
                    if operation == "test":
                        if _mqtt_endpoint_online(host, port):
                            message = f"MQTT 연결 가능: {host}:{port}"
                            handler._redirect("/mqtt?msg=" + urllib.parse.quote(message))
                        else:
                            handler._redirect(
                                "/mqtt?err=" + urllib.parse.quote(f"MQTT 연결 실패: {host}:{port}")
                            )
                        return
                    applier = getattr(web, "_seer_mqtt_applier", None)
                    if applier is None:
                        raise RuntimeError("MQTT 설정 적용 기능이 초기화되지 않았습니다")
                    ok, message = applier(host, port)
                    if not ok:
                        raise RuntimeError(message)
                    web._audit(handler, "mqtt", "mqtt:update", f"{host}:{port}")
                    handler._redirect("/mqtt?msg=" + urllib.parse.quote(str(message)))
                except (ValueError, TypeError, RuntimeError, OSError) as exc:
                    handler._redirect(
                        "/mqtt?err=" + urllib.parse.quote(f"{type(exc).__name__}: {exc}")
                    )
                return
            if path == "/sql":
                if sql_bridge is None:
                    handler._redirect("/sql?err=" + urllib.parse.quote("MS-SQL bridge가 초기화되지 않았습니다."))
                    return
                supplied_csrf = str(form.get("csrf_token", "") or "")
                if not supplied_csrf or not hmac.compare_digest(supplied_csrf, str(web._csrf)):
                    handler._redirect("/sql?err=" + urllib.parse.quote("CSRF token mismatch"))
                    return
                operation = str(form.get("operation", "connect") or "connect").strip().lower()
                if operation == "disconnect":
                    sql_bridge.disconnect()
                    handler._redirect("/sql?msg=" + urllib.parse.quote("MS-SQL 자동제어 연결을 해제했습니다."))
                    return
                if operation == "emergency_switch":
                    robot_key = str(form.get("robot_key", "") or "").strip()
                    if not robot_key:
                        handler._redirect("/sql?err=" + urllib.parse.quote("비상정지할 AMR을 선택하세요"))
                        return
                    sql_bridge.disconnect(reason="SQL 메뉴 비상정지 실행 전 자동제어 연결 해제")
                    sql_bridge.record_operator_event("EMERGENCY", f"SQL 메뉴 비상정지 스위치 실행 · robot={robot_key}", level="WARN")
                    forwarded = {
                        "csrf_token": supplied_csrf,
                        "action_type": "seerEmergencySwitch",
                        "return_to": "/sql",
                    }
                    web._post_action(handler, robot_key, forwarded)
                    return
                raw = {
                    "robot_key": str(form.get("robot_key", "") or "").strip(),
                    "robot_id": "Lab2m",
                    "peer_robot_id": "",
                    "server": str(form.get("server", "") or "").strip(),
                    "port": str(form.get("port", "1433") or "1433").strip(),
                    "database": str(form.get("database", "DB_AMR") or "DB_AMR").strip(),
                    "username": str(form.get("username", "") or "").strip(),
                    "windows_auth": str(form.get("windows_auth", "") or "").lower() in {"1", "true", "on", "yes"},
                    "driver": str(form.get("driver", "ODBC Driver 18 for SQL Server") or "ODBC Driver 18 for SQL Server").strip(),
                    "schema": str(form.get("schema", "dbo") or "dbo").strip(),
                    "table": str(form.get("table", "TB_AMR") or "TB_AMR").strip(),
                    "poll_interval_sec": str(form.get("poll_interval_sec", "0.5") or "0.5").strip(),
                    "command_timeout_sec": str(form.get("command_timeout_sec", "900") or "900").strip(),
                    "camera_dock_mode": str(form.get("camera_dock_mode", "marker_charge_creep") or "marker_charge_creep"),
                    "encrypt": str(form.get("encrypt", "") or "").lower() in {"1", "true", "on", "yes"},
                    "trust_server_certificate": str(form.get("trust_server_certificate", "") or "").lower() in {"1", "true", "on", "yes"},
                    "lock_webui": False,
                    "auto_connect": False,
                    "startup_clear_commands": False,
                }
                password = str(form.get("password", "") or "")
                try:
                    remembered_cfg = sql_bridge.remember_config(raw, password=password)
                    launch_path = Path(getattr(web, "_seer_launch_config_path", DEFAULT_LAUNCH_CONFIG_PATH))
                    sql_to_save = remembered_cfg.persisted()
                    if not remembered_cfg.windows_auth:
                        effective_password = password
                        if not effective_password:
                            try:
                                previous_sql = dict(load_launch_config(launch_path, missing_ok=True).get("sql", {}) or {})
                                effective_password = str(previous_sql.get("password", "") or "")
                            except Exception:
                                effective_password = ""
                        if effective_password:
                            sql_to_save["password"] = effective_password
                    save_launch_config(launch_path, sql=sql_to_save)
                    if operation == "test":
                        message = sql_bridge.test_connection(raw, password=password)
                    elif operation == "create_test_db":
                        message = sql_bridge.create_test_database_and_table(raw, password=password)
                        try:
                            web._seer_sql_tables = tuple(sql_bridge.list_tables(raw, password=password))
                        except Exception:
                            pass
                    elif operation == "create_table":
                        message = sql_bridge.create_default_table(raw, password=password)
                        try:
                            web._seer_sql_tables = tuple(sql_bridge.list_tables(raw, password=password))
                        except Exception:
                            pass
                    elif operation == "reset_lab2m":
                        sql_bridge.create_default_table(raw, password=password)
                        message = sql_bridge.reset_lab2m_row(remove_other_rows=True)
                    elif operation == "connect":
                        sql_bridge.create_default_table(raw, password=password)
                        cfg = sql_bridge.configure(raw, password=password)
                        message = f"MS-SQL 자동동기화 시작 · {cfg.schema}.{cfg.table} · amr_id={cfg.robot_id}"
                    else:
                        raise ValueError(f"지원하지 않는 SQL operation: {operation}")
                    handler._redirect("/sql?msg=" + urllib.parse.quote(str(message)))
                except Exception as exc:  # noqa: BLE001 - operator-facing DB error
                    handler._redirect(
                        "/sql?err=" + urllib.parse.quote(f"{type(exc).__name__}: {exc}")
                    )
                return

            def _sql_manual_control_request(request_path: str) -> bool:
                parts = request_path.strip("/").split("/")
                if len(parts) == 3 and parts[0] == "adapter" and parts[2] in {"action", "manual"}:
                    return True
                return request_path in {
                    "/recipe-builder/action",
                    "/seer/docking/action",
                    "/seer/docking/calibration/manual",
                    "/vda5050",
                }

            if sql_bridge is not None and bool(sql_bridge.status().get("enabled", False)) and _sql_manual_control_request(path):
                action_type = str(form.get("action_type", "") or form.get("operation", "") or "manual-command").strip()
                parts = path.strip("/").split("/")
                if action_type == "seerStartCharging" and len(parts) == 3 and parts[0] == "adapter" and parts[2] == "action":
                    reason = _manual_charge_sql_block(sql_bridge.status(), urllib.parse.unquote(parts[1]))
                    if reason:
                        handler._redirect("/sql?err=" + urllib.parse.quote(reason))
                        return
                elif action_type == "seerEmergencySwitch":
                    sql_bridge.disconnect(reason="비상정지 수동 실행 전 SQL 자동제어 연결 해제")
                    sql_bridge.record_operator_event("EMERGENCY", f"수동 비상정지 · path={path}", level="WARN")
                elif str(form.get("sql_disconnect_confirmed", "") or "").lower() in {"1", "true", "on", "yes"}:
                    sql_bridge.disconnect(reason=f"수동 명령 실행을 위해 SQL 자동제어 연결 해제 · {action_type}")
                    sql_bridge.record_operator_event("MANUAL_OVERRIDE", f"SQL 연결 해제 후 수동 명령 허용 · {action_type} · path={path}", level="WARN")
                else:
                    message = "현재 SQL 자동제어 연결 중입니다. SQL 연결을 끊고 수동 명령을 실행할지 확인해야 합니다."
                    if path in {"/recipe-builder/action", "/seer/docking/calibration/manual"} or path.endswith("/manual"):
                        handler._json(409, {"ok": False, "delivered": False, "error": message})
                    else:
                        target = str(form.get("return_to", "") or "/sql").strip()
                        if not target.startswith("/") or target.startswith("//"):
                            target = "/sql"
                        separator = "&" if "?" in target else "?"
                        handler._redirect(target + separator + "err=" + urllib.parse.quote(message))
                    return
            if path == "/seer/charger/manual" or (path == "/seer/auto-charge" and str(form.get("operation", "") or "").strip() == "charger_manual"):
                def charger_error(message: str, status: int = 409, *,
                                  block_code: str = "SAFETY_CONDITION_NOT_MET",
                                  observed_connection: str | None = None) -> None:
                    # Local WebUI safety decision; NOT a charger API error.
                    handler._json(status, {
                        "ok": False, "error": str(message), "block_code": block_code,
                        "error_origin": "WEBUI_SAFETY_INTERLOCK", "command_sent": False,
                        "observed_amr_connection": observed_connection,
                        "charger_port": 19106, "read_only_get_status_allowed": True,
                        "build": "CHARGER_RBK16_1001_ROBOSHOP_EXACT_HEADER_20261020",
                    })
                supplied_csrf = str(form.get("csrf_token", "") or "")
                if not supplied_csrf or not hmac.compare_digest(supplied_csrf, str(web._csrf)):
                    charger_error("CSRF token mismatch")
                    return
                key = str(form.get("key", "") or "").strip()
                spec = web._specs.get(key)
                if spec is None or getattr(spec, "manufacturer", "") != "seer":
                    charger_error("unknown SEER AMR")
                    return
                binding_error = _seer_binding_error(web, key)
                if binding_error:
                    charger_error(binding_error)
                    return
                action = str(form.get("action", "") or "").strip()
                if action not in CHARGER_MANUAL_ACTIONS:
                    charger_error("지원하지 않는 ChargerApp 요청")
                    return
                if str(form.get("safety_confirmed", "") or "").strip().lower() not in {"true", "1", "yes", "on"}:
                    charger_error("시험 요청 전 현장 안전 확인이 필요합니다")
                    return
                if action == "start_charge" and sql_bridge is not None:
                    sql_reason = _manual_charge_sql_block(sql_bridge.status(), key)
                    if sql_reason:
                        charger_error(sql_reason, block_code="SQL_MOVE_OR_DOCK_PENDING")
                        return
                binding = (getattr(web, "_seer_member_bindings", {}) or {}).get(key, {}) or {}
                charger_ip = str(binding.get("charger_ip", "") or "").strip()
                # Active docking / autocharge must not conflict with manual charge commands.
                view = _SEER_MAP_VIEWS.get(key, {})
                controller = read_controller_status_cache(view.get("controller_status_path")) if view.get("controller_status_path") is not None else {}
                controller = controller if isinstance(controller, Mapping) else {}
                dock_state = controller.get("dock_charge")
                dock_state = dock_state if isinstance(dock_state, Mapping) else {}
                active_charge = bool(controller.get("auto_charge_cycle_active", False))
                active_dock = str(dock_state.get("state", "") or "").lower() in {"running", "accepted", "initializing"}
                # A live task/owner is distinct from a completed SOC maintenance
                # cycle. New Adapters publish authoritative owner liveness.
                active_dock = bool(controller.get('auto_charge_work_active',active_dock))
                if action == 'stop_charge' and _controller_mode3_dock_active(controller):
                    # The contact owner must stop its START keeper before it
                    # issues physical STOP. Sending 19106 STOP here would race
                    # a correctly functioning keeper that repairs lost START.
                    delivered, transport_message, cancel_id = _sql_bridge_cancel_dock(web, key)
                    pending = bool(delivered and cancel_id)
                    message = ('카메라 3번 충전 중단 요청 전달 · 도킹 및 충전 정리 완료 확인 대기'
                               if pending else f'카메라 3번 충전중단 요청 미전송: {transport_message or "취소 actionId 없음"}')
                    result = {'ok': pending, 'pending': pending, 'sent': False,
                        'command_sent': False, 'acknowledged': False, 'verified': False,
                        'stop_completed': False, 'action': action, 'charger_ip': charger_ip,
                        'port': 19106, 'message': message, 'error': None if pending else message,
                        'cancel_action_sent': pending, 'cancel_action_id': cancel_id if pending else '',
                        'response_stage': 'MODE3_STOP_REQUESTED' if pending else 'NOT_SENT',
                        'error_origin': None if pending else 'MODE3_CANCEL_TRANSPORT',
                        'transport_message': str(transport_message or '')}
                    with _SEER_CHARGER_MANUAL_LOCK:
                        _SEER_CHARGER_MANUAL_LAST[key] = result
                    web._audit(handler, key, 'charger:mode3-stop-request',
                               f'cancel_action={result["cancel_action_id"]} delivered={pending} physical_verified=False')
                    handler._json(202 if pending else 502, result)
                    return
                if action=='stop_charge' and active_charge:
                    # The Adapter latches operator intent before serialized STOP,
                    # preventing an automatic CP/charge keeper from undoing it.
                    delivered,message,stop_id=_charger_stop_via_adapter(web,key)
                    result=dict(ok=delivered,pending=delivered,sent=False,command_sent=False,
                        acknowledged=False,verified=False,stop_completed=False,action=action,
                        cancel_action_sent=delivered,cancel_action_id=stop_id,
                        response_stage='CHARGE_STOP_REQUESTED' if delivered else 'NOT_SENT',
                        message='Adapter 충전 중단 전달 · 실상태 확인 대기' if delivered else message,
                        error=None if delivered else message)
                    with _SEER_CHARGER_MANUAL_LOCK:_SEER_CHARGER_MANUAL_LAST[key]=result
                    handler._json(202 if delivered else 502,result)
                    return
                if not charger_ip:
                    charger_error("충전기 IP 미등록: Auto Charge에서 충전기 IP를 저장하세요")
                    return
                if action != "stop_charge":
                    snapshot = web._monitor_snapshot(key)
                    if snapshot is None or str(getattr(snapshot, "connection_state", "") or "").upper() != "ONLINE":
                        observed_connection = str(getattr(snapshot, "connection_state", "없음") or "없음") if snapshot is not None else "스냅샷 없음"
                        charger_error(
                            f"AMR ONLINE 상태 확인 실패 (현재 기록={observed_connection}): 충전 중지 외 제어 금지. 19106 읽기 전용 상태 조회는 가능합니다",
                            block_code="AMR_ONLINE_NOT_CONFIRMED",
                            observed_connection=observed_connection)
                        return
                    if not controller:
                        charger_error("컨트롤러 최신 상태 수신 대기: 충전 중지 외 제어 금지")
                        return
                    task = controller.get("task_status")
                    if task is None or str(task).strip() in {"1", "2", "3"}:
                        charger_error("Task 상태 확인 불가 또는 활성 주행 중: ChargerApp 제어 차단")
                        return
                    # A charging mode switch is handled by STOP -> 19106 stop verification
                    # -> MODE in the single locked sequence, not by blind prohibition.
                    if action == "start_charge":
                        do_state = _charger_do_feedback(key, int(binding.get("charge_do", 2)))
                        if (do_state.get("known") is not True or do_state.get("state") is not True) and str(form.get("confirm_do2_on", "") or "").lower() not in {"true", "1", "yes", "on"}:
                            charger_error("AMR DO2 OFF 또는 상태 미확인: ON 실행을 승인한 후 다시 요청하세요",
                                          block_code="DO2_CONFIRM_REQUIRED")
                            return
                completed_charge = bool((controller.get('dock_soc_policy') or {}).get('completed'))
                safety_inputs=controller.get('safety_inputs') or {}
                stop_active=(isinstance(safety_inputs,Mapping)
                    and any(safety_inputs.get(name) is True for name in ('emergency','driver_emc','soft_emc')))
                if action == 'start_charge' and not active_dock and (
                        controller.get('auto_charge_cp') or active_charge or completed_charge or stop_active):
                    delivered,message,start_id=_charger_start_via_adapter(web,key)
                    result=dict(ok=delivered,pending=delivered,sent=False,command_sent=False,
                        acknowledged=False,verified=False,action=action,action_id=start_id,
                        response_stage='CHARGE_START_REQUESTED' if delivered else 'NOT_SENT',
                        message='Adapter 수동 충전 재시작 전달 · 현재 AMR charging 실상태 확인 대기' if delivered else message,
                        error=None if delivered else message)
                    with _SEER_CHARGER_MANUAL_LOCK:_SEER_CHARGER_MANUAL_LAST[key]=result
                    handler._json(202 if delivered else 502,result)
                    return
                manual_mode_while_waiting = action == 'manual_mode' and active_charge and not active_dock
                if action != "stop_charge" and (active_dock or (active_charge and not manual_mode_while_waiting)):
                    charger_error("자동충전/도킹 작업 실행 중에는 수동 ChargerApp 제어를 차단합니다")
                    return
                # Charger mode and electrical state are read exclusively through
                # 19106 getStatus in _charger_execute_sequence, without using the legacy status endpoint.
                # Prevent rapid repeated requests and concurrent operator commands to same AMR.
                now = time.monotonic()
                with _SEER_CHARGER_MANUAL_LOCK:
                    last_at = float(_SEER_CHARGER_MANUAL_AT.get(key, 0.0) or 0.0)
                    if now - last_at < 3.0:
                        recent = True
                    else:
                        recent = False
                        _SEER_CHARGER_MANUAL_AT[key] = now
                if recent:
                    charger_error("중복 전송 방지: 3초 후 다시 시도하세요")
                    return
                try:
                    mode_policy = {"require_stopped_output": True} if manual_mode_while_waiting else {}
                    result = _charger_execute_sequence(
                        web, key, charger_ip, action, int(binding.get("charge_do", 2)),
                        str(form.get("confirm_do2_on", "") or "").lower() in {"true", "1", "yes", "on"},
                        **mode_policy,
                    )
                    with _SEER_CHARGER_MANUAL_LOCK:
                        _SEER_CHARGER_MANUAL_LAST[key] = result
                    web._audit(handler, key, "charger:manual-trial", f"charger_ip={charger_ip} action={action} sent={result['sent']} ack={result['acknowledged']} verified={result['verified']}")
                    message = result["message"]
                    # A transmitted control packet is NOT an accepted command.
                    # 40002 or missing ret_code must be returned as an API rejection.
                    accepted = bool(result.get("acknowledged", False))
                    handler._json(200 if accepted else 502, {
                        "ok": accepted,
                        "error": message if not accepted else None,
                        "message": message,
                        "sent": bool(result["sent"]),
                        "command_sent": bool(result["sent"]),
                        "verified": bool(result.get("verified", False)),
                        "acknowledged": bool(result.get("acknowledged", False)),
                        "response_json": result.get("response_json"),
                        "ret_code": result.get("ret_code"),
                        "roboshop_comparison": result.get("roboshop_comparison"),
                        "error_origin": "CHARGER_API_RESPONSE" if not result.get("acknowledged") else None,
                        "readback_19106": result.get("readback_19106"),
                        "sequence_steps": result.get("sequence_steps", []),
                        "response_hex": result.get("response_hex", ""),
                        "response_header": result.get("response_header"),
                        "response_bytes": result.get("response_bytes", 0),
                        "response_stage": result.get("response_stage", ""),
                        "elapsed_ms": result.get("elapsed_ms"),
                        "tcp_connected_ms": result.get("tcp_connected_ms"),
                        "request_sent_ms": result.get("request_sent_ms"),
                        "response_timeout_s": result.get("response_timeout_s"),
                        "request_hex": result.get("request_hex", ""),
                        "request_bytes": result.get("request_bytes"),
                        "request_header": result.get("request_header"),
                        "request_json": result.get("payload"),
                        "port": result.get("port", 19106),
                        "protocol": result.get("protocol", ""),
                        "protocol_recognized": result.get("protocol_recognized", False),
                        "charger_ip": charger_ip,
                        "action": action,
                        "build": "CHARGER_RBK16_1001_ROBOSHOP_EXACT_HEADER_20261020",
                    })
                except ChargerSequenceBlocked as exc:
                    handler._json(409, {"ok": False, "error": str(exc), "block_code": exc.code,
                        "error_origin": "CHARGER_SEQUENCE_INTERLOCK", "command_sent": None,
                        "read_only_get_status_allowed": True, "port": 19106})
                except (OSError, ValueError, TimeoutError) as exc:
                    message = f"ChargerApp 연결·전송 실패 (19106): {type(exc).__name__}: {exc}"
                    # Packet preview is computed locally and does not send a second command.
                    try:
                        preview = build_charger_control_preview(action)
                    except ValueError:
                        preview = {}
                    with _SEER_CHARGER_MANUAL_LOCK:
                        _SEER_CHARGER_MANUAL_LAST[key] = {
                            "message": message, "sent": False,
                            "response_stage": "TCP_CONNECT_OR_SEND_FAILED", **preview,
                            "charger_ip": charger_ip, "port": 19106,
                        }
                    handler._json(502, {"ok": False, "error": message,
                        "response_stage": "TCP_CONNECT_OR_SEND_FAILED", "sent": False,
                        "request_hex": preview.get("request_hex", ""),
                        "request_bytes": preview.get("request_bytes", 0),
                        "request_header": preview.get("request_header"),
                        "request_json": preview.get("payload"),
                        "charger_ip": charger_ip, "port": 19106})
                return
            if path == "/seer/auto-charge":
                target = "/auto-charge"
                supplied_csrf = str(form.get("csrf_token", "") or "")
                if not supplied_csrf or not hmac.compare_digest(supplied_csrf, str(web._csrf)):
                    handler._redirect(target + "?err=" + urllib.parse.quote("CSRF token mismatch"))
                    return
                key = str(form.get("key", "") or "").strip()
                spec = web._specs.get(key)
                if spec is None or getattr(spec, "manufacturer", "") != "seer":
                    handler._redirect(target + "?err=" + urllib.parse.quote("unknown SEER AMR"))
                    return
                try:
                    settings = {
                        "auto_charge_enabled": str(form.get("enabled", "") or "").lower() in {"1", "true", "on", "yes"},
                        "charger_auto_restore_enabled": str(form.get("charger_auto_restore_enabled", "") or "").lower() in {"1", "true", "on", "yes"},
                        "charger_ip": str(form.get("charger_ip", "") or "").strip(),
                        "auto_charge_mode": str(form.get("auto_charge_mode", "classic") or "classic").strip(),
                        "dock_charge_landmark": str(form.get("dock_charge_landmark", "LM1") or "LM1").strip(),
                        "dock_charge_mode": str(form.get("dock_charge_mode", "marker") or "marker").strip(),
                        "post_charge_push_distance_mm": float(form.get("post_charge_push_distance_mm", "2.0")),
                        "post_charge_target_dz_mm": _post_charge_target_dz_from_form(form),
                        "post_charge_push_speed_mps": _post_charge_push_speed_from_form(form),
                        "charge_cp": str(form.get("charge_cp", "") or "").strip(),
                        "low_soc": float(form.get("low_soc", "")),
                        "high_soc": float(form.get("high_soc", "")),
                        "charge_do": int(form.get("charge_do", "")),
                        "docked_signal_do": int(form.get("docked_signal_do", "")),
                        "poll_interval_sec": float(form.get("poll_interval_sec", "")),
                        "dock_confirm_count": int(form.get("dock_confirm_count", "")),
                        "reconnect_delay_sec": float(form.get("reconnect_delay_sec", "")),
                        "terminal_status_timeout_sec": float(form.get("terminal_status_timeout_sec", "3.0")),
                        "dock_position_tolerance_mm": float(form.get("dock_position_tolerance_mm", "")),
                        "dock_angle_tolerance_deg": float(form.get("dock_angle_tolerance_deg", "")),
                        "dock_release_position_tolerance_mm": float(form.get("dock_release_position_tolerance_mm", "")),
                        "dock_release_angle_tolerance_deg": float(form.get("dock_release_angle_tolerance_deg", "")),
                        "post_push_enabled": str(form.get("post_push_enabled", "") or "").lower() in {"1", "true", "on", "yes"},
                        "post_push_sql_enabled": str(form.get("post_push_sql_enabled", "") or "").lower() in {"1", "true", "on", "yes"},
                        "post_push_path_nav_enabled": str(form.get("post_push_path_nav_enabled", "") or "").lower() in {"1", "true", "on", "yes"},
                        "post_push_distance_mm": float(form.get("post_push_distance_mm", "")),
                        "post_push_speed_mps": float(form.get("post_push_speed_mps", "")),
                    }
                    applier = (getattr(web, "_seer_auto_charge_appliers", {}) or {}).get(key)
                    if applier is None:
                        raise RuntimeError("선택한 AMR의 자동충전 설정 저장 기능이 없습니다")
                    ok, message = applier(settings)
                    if not ok:
                        raise RuntimeError(message)
                    web._audit(
                        handler,
                        key,
                        "auto-charge:update",
                        f"enabled={settings['auto_charge_enabled']} cp={settings['charge_cp']} "
                        f"low={settings['low_soc']} high={settings['high_soc']} "
                        f"charge_do={settings['charge_do']} dock_do={settings['docked_signal_do']}",
                    )
                    handler._redirect(target + "?msg=" + urllib.parse.quote(str(message)))
                except (ValueError, TypeError, RuntimeError, OSError, SeerFleetError) as exc:
                    handler._redirect(target + "?err=" + urllib.parse.quote(str(exc)))
                return
            if path == "/seer/docking/calibration/manual":
                key = str(form.get("robot", "") or "").strip()
                spec = web._specs.get(key)
                if spec is None or getattr(spec, "manufacturer", "") != "seer":
                    handler._json(404, {"delivered": False, "error": "unknown SEER AMR"})
                    return
                supplied_csrf = str(form.get("csrf_token", "") or "")
                if not supplied_csrf or not hmac.compare_digest(supplied_csrf, str(web._csrf)):
                    handler._json(403, {"delivered": False, "error": "CSRF token mismatch"})
                    return
                binding_error = _seer_binding_error(web, key)
                if binding_error:
                    handler._json(409, {"delivered": False, "error": binding_error})
                    return
                direction = str(form.get("direction", "") or "").strip().lower()
                if direction == "stop":
                    try:
                        state = _read_docking_calibration_state(web, key)
                        state["manual_motion_until"] = time.time() + 0.9
                        state["manual_last_stop_at"] = time.time()
                        _write_docking_calibration_state(web, key, state)
                    except Exception:
                        pass
                    web._post_manual(handler, key, {"action_type": "manualStop"})
                    return
                state = _read_docking_calibration_state(web, key)
                if str(state.get("status", "") or "").lower() != "positioning":
                    handler._json(409, {"delivered": False, "error": "캘리브레이션 위치 조정은 Wizard의 positioning 단계에서만 가능합니다."})
                    return
                current_status, _preview_path = _read_camera_docking_status(web, key)
                current_run = str(current_status.get("run_mode", "") or "").upper()
                current_state = str(current_status.get("status", "") or "").lower()
                if current_state not in {"starting", "running"} or current_run != "PREVIEW":
                    handler._json(409, {"delivered": False, "error": "저속 위치 조정은 Camera PREVIEW가 실행 중일 때만 가능합니다. LIVE에서는 사용할 수 없습니다."})
                    return
                if str(form.get("armed", "") or "").lower() not in {"on", "1", "true"}:
                    handler._json(400, {"delivered": False, "error": "수동조작 활성화를 먼저 체크하세요."})
                    return
                limits = ManualDriveLimits.from_env()
                linear_max = min(0.05, float(limits.max_linear_mps))
                angular_max = min(5.0, float(limits.max_angular_deg_s))
                try:
                    linear = float(form.get("linear_mps", 0.025) or 0.025)
                    angular = float(form.get("angular_deg_s", 2.0) or 2.0)
                except (TypeError, ValueError):
                    handler._json(400, {"delivered": False, "error": "수동조작 속도 값이 올바르지 않습니다."})
                    return
                if not math.isfinite(linear) or not 0.01 <= linear <= linear_max:
                    handler._json(400, {"delivered": False, "error": f"캘리브레이션 전후진 속도는 0.01~{linear_max:.2f} m/s 범위여야 합니다."})
                    return
                if not math.isfinite(angular) or not 1.0 <= angular <= angular_max:
                    handler._json(400, {"delivered": False, "error": f"캘리브레이션 회전 속도는 1~{angular_max:.1f} deg/s 범위여야 합니다."})
                    return
                trans = 0.0
                rot = 0.0
                if direction == "forward":
                    trans = linear
                elif direction == "backward":
                    trans = -linear
                elif direction == "left":
                    rot = angular
                elif direction == "right":
                    rot = -angular
                else:
                    handler._json(400, {"delivered": False, "error": "지원하지 않는 수동조작 방향입니다."})
                    return
                try:
                    state["manual_motion_until"] = time.time() + 0.9
                    state["manual_last_motion_at"] = time.time()
                    _write_docking_calibration_state(web, key, state)
                except Exception:
                    pass
                web._post_manual(
                    handler,
                    key,
                    {
                        "action_type": "manualDrive",
                        "confirm": "on",
                        "armed": "on",
                        "trans": str(trans),
                        "rot": str(rot),
                        "speed": str(linear),
                        "lat": "0",
                    },
                )
                return
            if path == "/seer/docking/calibration":
                key = str(form.get("robot", "") or "").strip()
                spec = web._specs.get(key)
                if spec is None or getattr(spec, "manufacturer", "") != "seer":
                    handler._json(404, {"ok": False, "error": "unknown SEER AMR"})
                    return
                supplied_csrf = str(form.get("csrf_token", "") or "")
                if not supplied_csrf or not hmac.compare_digest(supplied_csrf, str(web._csrf)):
                    handler._json(403, {"ok": False, "error": "CSRF token mismatch"})
                    return
                binding_error = _seer_binding_error(web, key)
                if binding_error:
                    handler._json(409, {"ok": False, "error": binding_error})
                    return
                action = str(form.get("calibration_action", "") or "").strip().lower()
                current_status, _preview_path = _read_camera_docking_status(web, key)
                current_run = str(current_status.get("run_mode", "") or "").upper()
                current_state = str(current_status.get("status", "") or "").lower()

                if action in {"start", "reset"}:
                    if current_state in {"starting", "running"} and current_run == "LIVE":
                        handler._json(409, {"ok": False, "error": "LIVE 도킹 중에는 카메라 캘리브레이션을 시작할 수 없습니다."})
                        return
                    state = _default_docking_calibration_state(web, key)
                    state.update(
                        status="positioning",
                        step_index=0,
                        steps=[],
                        candidate=None,
                        saved=False,
                        started_at=time.time(),
                        message="1단계: AMR 회전중심을 마커 중심축 위에 놓고 차체 정면을 마커에 맞춘 뒤 약 0.70 m 위치로 이동하세요. 이후 1.00 m, 1.50 m 순서로 뒤로 이동하며 측정합니다.",
                    )
                    try:
                        state = _write_docking_calibration_state(web, key, state)
                    except (OSError, TimeoutError, ValueError) as exc:
                        handler._json(500, {"ok": False, "error": f"캘리브레이션 상태 초기화 실패: {exc}"})
                        return
                    handler._json(200, {"ok": True, "state": state})
                    return

                if action == "restore":
                    if current_state in {"starting", "running"}:
                        handler._json(409, {"ok": False, "error": "캘리브레이션 백업 복원 전에 Camera PREVIEW/LIVE를 정지해야 합니다."})
                        return
                    supplied_password = str(form.get("reauth_password", "") or "")
                    if not _docking_password_matches(web, supplied_password):
                        try:
                            web._audit(handler, key, "camera-calibration:restore", "rejected: password re-authentication failed")
                        except Exception:
                            pass
                        handler._json(403, {"ok": False, "error": "WebUI 로그인 비밀번호가 일치하지 않습니다."})
                        return
                    raw_backup = str(form.get("backup_json", "") or "")
                    if not raw_backup or len(raw_backup.encode("utf-8")) > 262144:
                        handler._json(400, {"ok": False, "error": "캘리브레이션 백업 JSON은 1~262144 bytes여야 합니다."})
                        return
                    try:
                        backup = json.loads(raw_backup)
                    except json.JSONDecodeError as exc:
                        handler._json(400, {"ok": False, "error": f"캘리브레이션 백업 JSON 오류: {exc}"})
                        return
                    try:
                        backup_schema = int(backup.get("schema", 0) or 0) if isinstance(backup, Mapping) else 0
                    except (TypeError, ValueError):
                        backup_schema = 0
                    if not isinstance(backup, Mapping) or str(backup.get("kind", "") or "") != "seer-camera-calibration-backup" or backup_schema not in {1, 2}:
                        handler._json(400, {"ok": False, "error": "지원하지 않는 캘리브레이션 백업 형식입니다."})
                        return
                    context = _docking_profile_context(web, key)
                    robot_ip = str(context.get("robot_ip", "") or "").strip()
                    backup_ip = str(backup.get("robot_ip", "") or "").strip()
                    if not robot_ip or backup_ip != robot_ip:
                        handler._json(409, {"ok": False, "error": f"이 백업은 선택한 AMR용이 아닙니다. backup={backup_ip or '-'} selected={robot_ip or '-'}"})
                        return
                    effective = context.get("effective", {}) if isinstance(context, Mapping) else {}
                    if not isinstance(effective, Mapping):
                        effective = {}
                    current_camera = effective.get("camera", {})
                    current_model = effective.get("robot_model", {})
                    backup_camera = backup.get("camera", {})
                    backup_model = backup.get("robot_model", {})
                    if not isinstance(current_camera, Mapping):
                        current_camera = {}
                    if not isinstance(current_model, Mapping):
                        current_model = {}
                    if not isinstance(backup_camera, Mapping):
                        backup_camera = {}
                    if not isinstance(backup_model, Mapping):
                        backup_model = {}
                    current_serial = str(current_camera.get("serial", "") or "").strip()
                    backup_serial = str(backup_camera.get("serial", "") or "").strip()
                    if current_serial and backup_serial and current_serial != backup_serial:
                        handler._json(409, {"ok": False, "error": f"RealSense serial이 다른 백업입니다. backup={backup_serial} selected={current_serial}"})
                        return
                    current_model_sha = str(current_model.get("model_file_sha256", "") or "").strip().lower()
                    backup_model_sha = str(backup_model.get("model_file_sha256", "") or "").strip().lower()
                    if current_model_sha and backup_model_sha and current_model_sha != backup_model_sha:
                        handler._json(409, {"ok": False, "error": "선택한 AMR의 .model SHA-256과 백업의 모델이 다릅니다."})
                        return
                    mount = backup.get("camera_mount", {})
                    if not isinstance(mount, Mapping):
                        handler._json(400, {"ok": False, "error": "백업에 camera_mount가 없습니다."})
                        return
                    xyz = mount.get("xyz_m")
                    rpy = mount.get("rpy_deg")
                    if not isinstance(xyz, (list, tuple)) or len(xyz) != 3 or not isinstance(rpy, (list, tuple)) or len(rpy) != 3:
                        handler._json(400, {"ok": False, "error": "백업 camera_mount의 XYZ/RPY 형식이 올바르지 않습니다."})
                        return
                    try:
                        xyz = [float(v) for v in xyz]
                        rpy = [float(v) for v in rpy]
                    except (TypeError, ValueError):
                        handler._json(400, {"ok": False, "error": "백업 camera_mount에 숫자가 아닌 값이 있습니다."})
                        return
                    if not all(math.isfinite(v) for v in xyz + rpy):
                        handler._json(400, {"ok": False, "error": "백업 camera_mount에 유한하지 않은 값이 있습니다."})
                        return
                    profile_path = context.get("profile_path")
                    if profile_path is None:
                        handler._json(409, {"ok": False, "error": "선택한 AMR의 profile 경로를 확인할 수 없습니다."})
                        return
                    existing = context.get("effective_profile") or context.get("profile") or profile_from_base_config(effective, robot_ip=robot_ip)
                    model_payload = dict(existing.get("robot_model", {})) if isinstance(existing, Mapping) and isinstance(existing.get("robot_model", {}), Mapping) else dict(current_model)
                    camera_payload = dict(existing.get("camera", {})) if isinstance(existing, Mapping) and isinstance(existing.get("camera", {}), Mapping) else dict(current_camera)
                    payload = {
                        "schema": 1,
                        "robot_ip": robot_ip,
                        "robot_model": model_payload,
                        "camera": {
                            "serial": str(camera_payload.get("serial", "") or ""),
                            "rotation_deg": int(camera_payload.get("rotation_deg", 0) or 0),
                        },
                        "camera_mount": {"xyz_m": xyz, "rpy_deg": rpy},
                    }
                    source_user = "?"
                    try:
                        source_user = web._auth_user(handler.headers.get("Authorization"))
                    except Exception:
                        pass
                    try:
                        saved = save_docking_profile(Path(profile_path), payload, expected_robot_ip=robot_ip, updated_by=source_user)
                    except (OSError, ValueError, TimeoutError) as exc:
                        handler._json(400, {"ok": False, "error": f"캘리브레이션 백업 복원 실패: {exc}"})
                        return
                    restored_state = _default_docking_calibration_state(web, key)
                    backup_state = backup.get("calibration_state", {})
                    if isinstance(backup_state, Mapping):
                        steps = backup_state.get("steps")
                        candidate = backup_state.get("candidate")
                        targets = backup_state.get("targets_m")
                        original_mount = backup_state.get("original_mount")
                        if isinstance(steps, list):
                            restored_state["steps"] = steps[:len(DEFAULT_TARGETS_M)]
                        if isinstance(candidate, Mapping):
                            restored_state["candidate"] = dict(candidate)
                        if isinstance(targets, list) and len(targets) == len(DEFAULT_TARGETS_M):
                            try:
                                restored_state["targets_m"] = [float(v) for v in targets]
                            except (TypeError, ValueError):
                                pass
                        if isinstance(original_mount, Mapping):
                            restored_state["original_mount"] = dict(original_mount)
                    restored_state.update(
                        status="saved",
                        step_index=len(restored_state.get("steps", [])),
                        saved=True,
                        saved_at=time.time(),
                        restored_at=time.time(),
                        saved_mount=saved.get("camera_mount", {}),
                        message="이 AMR IP의 카메라 extrinsic을 백업에서 복원했습니다. 다음 PREVIEW/LIVE부터 적용됩니다.",
                    )
                    try:
                        restored_state = _write_docking_calibration_state(web, key, restored_state)
                    except Exception:
                        pass
                    try:
                        web._audit(handler, key, "camera-calibration:restore", f"ip={robot_ip} camera_xyz={saved.get('camera_mount',{}).get('xyz_m',[])} camera_rpy={saved.get('camera_mount',{}).get('rpy_deg',[])}")
                    except Exception:
                        pass
                    handler._json(200, {"ok": True, "state": restored_state, "saved_mount": saved.get("camera_mount", {})})
                    return

                if action == "sample":
                    if current_state not in {"starting", "running"} or current_run != "PREVIEW":
                        handler._json(409, {"ok": False, "error": "측정 중에는 Camera PREVIEW가 실행 중이어야 합니다. LIVE는 사용하지 않습니다."})
                        return
                    state = _read_docking_calibration_state(web, key)
                    try:
                        step_index = int(state.get("step_index", 0) or 0)
                    except (TypeError, ValueError):
                        step_index = 0
                    targets = state.get("targets_m", [float(v) for v in DEFAULT_TARGETS_M])
                    if not isinstance(targets, list) or not 0 <= step_index < len(targets):
                        handler._json(409, {"ok": False, "error": "측정 단계가 이미 완료되었거나 상태가 올바르지 않습니다."})
                        return
                    try:
                        samples = json.loads(str(form.get("samples_json", "[]") or "[]"))
                    except json.JSONDecodeError as exc:
                        handler._json(400, {"ok": False, "error": f"측정 샘플 JSON 오류: {exc}"})
                        return
                    if not isinstance(samples, list) or len(samples) > 80:
                        handler._json(400, {"ok": False, "error": "측정 샘플은 최대 80개 frame까지 허용됩니다."})
                        return
                    context = _docking_profile_context(web, key)
                    cfg = context.get("effective", {})
                    t_marker_dock = cfg.get("t_marker_dock") if isinstance(cfg, Mapping) else None
                    try:
                        result = estimate_step(
                            samples,
                            target_distance_m=float(targets[step_index]),
                            t_marker_dock=t_marker_dock,
                        )
                    except (TypeError, ValueError) as exc:
                        state["status"] = "positioning"
                        state["message"] = f"{step_index + 1}단계 측정이 안정적이지 않습니다: {exc}. AMR를 정지시키고 같은 위치에서 다시 측정하세요."
                        try:
                            state = _write_docking_calibration_state(web, key, state)
                        except Exception:
                            pass
                        handler._json(422, {"ok": False, "error": str(exc), "state": state})
                        return
                    state["last_quality"] = result
                    if not bool(result.get("accepted", False)):
                        state["status"] = "positioning"
                        state["message"] = (
                            f"{step_index + 1}단계 품질검사가 통과하지 못했습니다. "
                            f"position p95={result.get('position_p95_mm','-')} mm (주요 축 {result.get('dominant_position_axis','-')}), "
                            f"angle p95={result.get('angle_p95_deg','-')}° (주요 축 {result.get('dominant_angle_axis','-')}). "
                            f"span={result.get('position_span_max_mm','-')} mm / {result.get('angle_span_max_deg','-')}°. "
                            f"robust inlier={result.get('inlier_count','-')}/{result.get('raw_sample_count',result.get('sample_count','-'))}. "
                            "AMR를 완전히 정지시킨 상태에서 같은 위치로 재측정하세요."
                        )
                        try:
                            state = _write_docking_calibration_state(web, key, state)
                        except Exception:
                            pass
                        handler._json(422, {"ok": False, "error": state["message"], "result": result, "state": state})
                        return
                    steps = list(state.get("steps", [])) if isinstance(state.get("steps", []), list) else []
                    if step_index < len(steps):
                        steps[step_index] = result
                    else:
                        steps.append(result)
                    state["steps"] = steps
                    state["step_index"] = step_index + 1
                    if step_index + 1 < len(targets):
                        next_target = float(targets[step_index + 1])
                        state["status"] = "positioning"
                        state["message"] = (
                            f"{step_index + 1}단계 완료. 다음 단계: AMR 회전중심은 계속 마커 중심축 위/정면으로 유지하고 "
                            f"LiDAR 기준 약 {next_target:.2f} m 위치로 옮긴 뒤 '현재 위치 측정'을 누르세요."
                        )
                    else:
                        try:
                            combined = combine_steps(steps, t_marker_dock=t_marker_dock)
                        except (TypeError, ValueError) as exc:
                            state["status"] = "failed"
                            state["candidate"] = None
                            state["message"] = f"3개 거리의 결과가 서로 일치하지 않습니다: {exc}. 캘리브레이션을 다시 시작하세요."
                        else:
                            state["candidate"] = combined
                            if bool(combined.get("accepted", False)):
                                state["status"] = "ready"
                                state["message"] = (
                                    "3단계 측정 완료. 보정 전/후 결과를 확인한 뒤 Preview를 정지하고 비밀번호를 입력해 저장하세요. "
                                    "저장 전까지 실제 도킹 설정은 바뀌지 않습니다."
                                )
                            else:
                                state["status"] = "failed"
                                state["message"] = (
                                    "거리별 측정은 끝났지만 최종 교차검증이 통과하지 못했습니다. "
                                    f"Y residual p95={combined.get('residual_y_p95_mm','-')} mm, "
                                    f"yaw p95={combined.get('residual_yaw_p95_deg','-')}°. 다시 측정하세요."
                                )
                    try:
                        state = _write_docking_calibration_state(web, key, state)
                    except (OSError, TimeoutError, ValueError) as exc:
                        handler._json(500, {"ok": False, "error": f"캘리브레이션 결과 저장 실패: {exc}"})
                        return
                    handler._json(200, {"ok": True, "state": state, "result": result})
                    return

                if action == "save":
                    if current_state in {"starting", "running"}:
                        handler._json(409, {"ok": False, "error": "보정값 저장 전에 Camera PREVIEW/LIVE를 정지해야 합니다."})
                        return
                    supplied_password = str(form.get("reauth_password", "") or "")
                    if not _docking_password_matches(web, supplied_password):
                        try:
                            web._audit(handler, key, "camera-calibration:save", "rejected: password re-authentication failed")
                        except Exception:
                            pass
                        handler._json(403, {"ok": False, "error": "WebUI 로그인 비밀번호가 일치하지 않습니다."})
                        return
                    state = _read_docking_calibration_state(web, key)
                    candidate = state.get("candidate")
                    if str(state.get("status", "") or "") not in {"ready", "saved"} or not isinstance(candidate, Mapping) or not bool(candidate.get("accepted", False)):
                        handler._json(409, {"ok": False, "error": "저장 가능한 캘리브레이션 결과가 없습니다. 3단계 측정을 먼저 완료하세요."})
                        return
                    mount = candidate.get("mount", {})
                    if not isinstance(mount, Mapping):
                        handler._json(409, {"ok": False, "error": "캘리브레이션 mount 결과가 없습니다."})
                        return
                    context = _docking_profile_context(web, key)
                    profile_path = context.get("profile_path")
                    robot_ip = str(context.get("robot_ip", "") or "").strip()
                    if profile_path is None or not robot_ip:
                        handler._json(409, {"ok": False, "error": "선택한 AMR의 runtime/profile 경로를 확인할 수 없습니다."})
                        return
                    existing = context.get("effective_profile") or context.get("profile") or profile_from_base_config(context.get("effective", {}), robot_ip=robot_ip)
                    model_payload = dict(existing.get("robot_model", {})) if isinstance(existing, Mapping) and isinstance(existing.get("robot_model", {}), Mapping) else dict((context.get("editable", {}) or {}).get("robot_model", {}))
                    camera_payload = dict(existing.get("camera", {})) if isinstance(existing, Mapping) and isinstance(existing.get("camera", {}), Mapping) else dict((context.get("editable", {}) or {}).get("camera", {}))
                    existing_limits = (
                        dict(existing.get("docking_limits", {}))
                        if isinstance(existing, Mapping) and isinstance(existing.get("docking_limits", {}), Mapping)
                        else {}
                    )
                    payload = {
                        "schema": 1,
                        "robot_ip": robot_ip,
                        "robot_model": model_payload,
                        "camera": {
                            "serial": str(camera_payload.get("serial", "") or ""),
                            "rotation_deg": int(camera_payload.get("rotation_deg", 0) or 0),
                        },
                        "camera_mount": {
                            "xyz_m": list(mount.get("xyz_m", ())),
                            "rpy_deg": list(mount.get("rpy_deg", ())),
                        },
                        "docking_limits": {
                            "final_base_wall_distance_m": existing_limits.get("final_base_wall_distance_m", 0.72),
                            "straight_only_entry_gate_enabled": existing_limits.get("straight_only_entry_gate_enabled", True),
                            "straight_only_entry_wall_distance_m": existing_limits.get("straight_only_entry_wall_distance_m", 1.20),
                        },
                    }
                    source_user = "?"
                    try:
                        source_user = web._auth_user(handler.headers.get("Authorization"))
                    except Exception:
                        pass
                    try:
                        saved = save_docking_profile(Path(profile_path), payload, expected_robot_ip=robot_ip, updated_by=source_user)
                    except (OSError, ValueError, TimeoutError) as exc:
                        handler._json(400, {"ok": False, "error": f"보정값 저장 실패: {exc}"})
                        return
                    state["status"] = "saved"
                    state["saved"] = True
                    state["saved_at"] = time.time()
                    state["saved_mount"] = saved.get("camera_mount", {})
                    state["message"] = "카메라 extrinsic 보정값을 이 AMR IP에 저장했습니다. 다음 PREVIEW/LIVE부터 적용됩니다."
                    try:
                        state = _write_docking_calibration_state(web, key, state)
                    except Exception:
                        pass
                    try:
                        web._audit(handler, key, "camera-calibration:save", f"ip={robot_ip} camera_xyz={saved.get('camera_mount',{}).get('xyz_m',[])} camera_rpy={saved.get('camera_mount',{}).get('rpy_deg',[])}")
                    except Exception:
                        pass
                    handler._json(200, {"ok": True, "state": state, "saved_mount": saved.get("camera_mount", {})})
                    return

                handler._json(400, {"ok": False, "error": "unsupported calibration action"})
                return

            if path == "/seer/docking/model-upload":
                key = str(form.get("robot", "") or "").strip()
                spec = web._specs.get(key)
                if spec is None or getattr(spec, "manufacturer", "") != "seer":
                    handler._json(404, {"ok": False, "error": "unknown SEER AMR"})
                    return
                binding_error = _seer_binding_error(web, key)
                if binding_error:
                    handler._json(409, {"ok": False, "error": binding_error})
                    return
                status, _preview_path = _read_camera_docking_status(web, key)
                if str(status.get("status", "") or "").lower() in {"starting", "running"}:
                    handler._json(409, {"ok": False, "error": "도킹/미리보기 실행 중에는 모델 파일을 변경할 수 없습니다."})
                    return
                supplied_password = str(form.get("reauth_password", "") or "")
                if not _docking_password_matches(web, supplied_password):
                    try:
                        web._audit(handler, key, "docking-model:upload", "rejected: password re-authentication failed")
                    except Exception:
                        pass
                    handler._json(403, {"ok": False, "error": "WebUI 로그인 비밀번호가 일치하지 않습니다."})
                    return

                context = _docking_profile_context(web, key)
                profile_path = context.get("profile_path")
                model_path = context.get("model_path")
                robot_ip = str(context.get("robot_ip", "") or "").strip()
                if profile_path is None or model_path is None or not robot_ip:
                    handler._json(409, {"ok": False, "error": "선택한 AMR의 runtime/model 경로를 확인할 수 없습니다."})
                    return

                upload_id = str(form.get("upload_id", "") or "").strip().lower()
                if len(upload_id) != 32 or any(ch not in "0123456789abcdef" for ch in upload_id):
                    handler._json(400, {"ok": False, "error": "invalid model upload id"})
                    return
                original_name = str(form.get("original_name", "") or "").strip()
                if not original_name or Path(original_name).name != original_name or not original_name.lower().endswith(".model") or len(original_name) > 255:
                    handler._json(400, {"ok": False, "error": "모델 파일명은 안전한 .model 파일명이어야 합니다."})
                    return
                try:
                    chunk_index = int(form.get("chunk_index", "-1"))
                    chunk_total = int(form.get("chunk_total", "0"))
                    file_size = int(form.get("file_size", "0"))
                except (TypeError, ValueError):
                    handler._json(400, {"ok": False, "error": "invalid model upload chunk metadata"})
                    return
                if file_size < 1 or file_size > MAX_MODEL_FILE_BYTES:
                    handler._json(413, {"ok": False, "error": f".model 파일은 최대 {MAX_MODEL_FILE_BYTES} bytes까지 허용됩니다."})
                    return
                expected_total = (file_size + MODEL_UPLOAD_CHUNK_BYTES - 1) // MODEL_UPLOAD_CHUNK_BYTES
                if chunk_total != expected_total or chunk_index < 0 or chunk_index >= chunk_total:
                    handler._json(400, {"ok": False, "error": "invalid model upload chunk sequence"})
                    return
                encoded = str(form.get("chunk_b64", "") or "").strip()
                if not encoded or len(encoded) > 50000:
                    handler._json(400, {"ok": False, "error": "invalid model upload chunk payload"})
                    return
                try:
                    padded = encoded + ("=" * ((4 - (len(encoded) % 4)) % 4))
                    chunk = base64.urlsafe_b64decode(padded.encode("ascii"))
                except Exception:
                    handler._json(400, {"ok": False, "error": "model upload chunk is not valid base64url"})
                    return
                expected_chunk_size = min(
                    MODEL_UPLOAD_CHUNK_BYTES,
                    file_size - chunk_index * MODEL_UPLOAD_CHUNK_BYTES,
                )
                if len(chunk) != expected_chunk_size:
                    handler._json(400, {"ok": False, "error": "model upload chunk size mismatch"})
                    return

                runtime_dir = Path(profile_path).parent
                part_path = runtime_dir / f".seer-docking-model-upload-{upload_id}.part"
                try:
                    runtime_dir.mkdir(parents=True, exist_ok=True)
                    if chunk_index == 0:
                        with part_path.open("wb") as handle:
                            handle.write(chunk)
                    else:
                        expected_offset = chunk_index * MODEL_UPLOAD_CHUNK_BYTES
                        if not part_path.is_file() or part_path.stat().st_size != expected_offset:
                            raise ValueError("model upload chunks arrived out of order")
                        with part_path.open("ab") as handle:
                            handle.write(chunk)
                except (OSError, ValueError) as exc:
                    handler._json(409, {"ok": False, "error": f"모델 업로드 조각 저장 실패: {exc}"})
                    return

                if chunk_index + 1 < chunk_total:
                    handler._json(200, {"ok": True, "complete": False, "chunk_index": chunk_index})
                    return

                try:
                    raw_model = part_path.read_bytes()
                    if len(raw_model) != file_size:
                        raise ValueError("assembled model file size mismatch")
                    parsed_model = parse_seer_model_bytes(raw_model, source_name=original_name)
                    base_cfg = json.loads((SEER_CLIENT_ROOT / "config" / "docking.json").read_text(encoding="utf-8"))
                    payload = profile_from_base_config(base_cfg, robot_ip=robot_ip)
                    payload["robot_model"].update(parsed_model)
                    payload["camera"] = {
                        "serial": form.get("camera_serial", ""),
                        "rotation_deg": form.get("camera_rotation_deg", "0"),
                    }
                    payload["camera_mount"] = {
                        "xyz_m": [form.get("camera_x_m", ""), form.get("camera_y_m", ""), form.get("camera_z_m", "")],
                        "rpy_deg": [form.get("camera_roll_deg", ""), form.get("camera_pitch_deg", ""), form.get("camera_yaw_deg", "")],
                    }
                    payload["docking_limits"] = {
                        "final_base_wall_distance_m": form.get("final_base_wall_distance_m", "0.72"),
                        "straight_only_entry_gate_enabled": form.get("straight_only_entry_gate_enabled", "true"),
                        "straight_only_entry_wall_distance_m": form.get("straight_only_entry_wall_distance_m", "1.20"),
                    }
                    source_user = "?"
                    try:
                        source_user = web._auth_user(handler.headers.get("Authorization"))
                    except Exception:
                        pass
                    # Replace model + profile as one logical operation. Keep a
                    # rollback copy because model and profile are two separate
                    # files: if the profile write or immediate re-read fails,
                    # restore the previous pair instead of leaving stale model
                    # bytes with old metadata.
                    model_path_obj = Path(model_path)
                    profile_path_obj = Path(profile_path)
                    old_model_bytes = model_path_obj.read_bytes() if model_path_obj.is_file() else None
                    old_profile_bytes = profile_path_obj.read_bytes() if profile_path_obj.is_file() else None
                    try:
                        save_docking_model_file(model_path_obj, raw_model)
                        saved = save_docking_profile(
                            profile_path_obj,
                            payload,
                            expected_robot_ip=robot_ip,
                            updated_by=source_user,
                        )
                        # Do not trust the just-written in-memory payload. Re-open
                        # the exact files through the same path used by PREVIEW/
                        # LIVE and prove the new model is really authoritative.
                        reloaded_profile = load_docking_profile(
                            profile_path_obj, expected_robot_ip=robot_ip
                        )
                        if reloaded_profile is None:
                            raise ValueError("saved docking profile disappeared during model replacement")
                        reloaded_profile = profile_with_model_file(
                            reloaded_profile, profile_path=profile_path_obj
                        )
                        reloaded_model = reloaded_profile.get("robot_model", {})
                        expected_sha = str(parsed_model.get("model_file_sha256", "") or "")
                        if str(reloaded_model.get("model_file_sha256", "") or "") != expected_sha:
                            raise ValueError("reloaded model SHA-256 does not match the selected .model")
                        if str(reloaded_model.get("model_file_name", "") or "") != original_name:
                            raise ValueError("reloaded model filename does not match the selected .model")
                        if str(reloaded_model.get("name", "") or "") != str(parsed_model.get("name", "") or ""):
                            raise ValueError("reloaded model name does not match the selected .model")
                        saved = reloaded_profile
                        # Model geometry changed: discard the old persisted world
                        # axis so the next PREVIEW/LIVE starts with fresh geometry
                        # instead of reusing an anchor produced by another model.
                        try:
                            (profile_path_obj.parent / "seer-docking-world-axis-lock.json").unlink()
                        except FileNotFoundError:
                            pass
                    except Exception:
                        try:
                            if old_model_bytes is None:
                                model_path_obj.unlink(missing_ok=True)
                            else:
                                save_docking_model_file(model_path_obj, old_model_bytes)
                        except Exception:
                            pass
                        try:
                            if old_profile_bytes is None:
                                profile_path_obj.unlink(missing_ok=True)
                            else:
                                tmp_restore = profile_path_obj.with_name(profile_path_obj.name + ".restore")
                                tmp_restore.write_bytes(old_profile_bytes)
                                os.replace(tmp_restore, profile_path_obj)
                        except Exception:
                            pass
                        raise
                    try:
                        part_path.unlink()
                    except OSError:
                        pass
                except (OSError, ValueError, json.JSONDecodeError, TimeoutError) as exc:
                    try:
                        part_path.unlink()
                    except OSError:
                        pass
                    handler._json(400, {"ok": False, "error": f"모델 파일 적용 실패: {exc}"})
                    return
                try:
                    model = saved.get("robot_model", {})
                    mount = saved.get("camera_mount", {})
                    web._audit(
                        handler,
                        key,
                        "docking-model:upload",
                        f"ip={robot_ip} file={model.get('model_file_name','')} sha256={model.get('model_file_sha256','')} model={model.get('name','')} camera_xyz={mount.get('xyz_m',[])} camera_rpy={mount.get('rpy_deg',[])}",
                    )
                except Exception:
                    pass
                applied_model = saved.get("robot_model", {}) if isinstance(saved, Mapping) else {}
                handler._json(200, {
                    "ok": True,
                    "complete": True,
                    "message": (
                        f"{robot_ip}에 {original_name} 적용 완료 · "
                        f"runtime 재읽기 확인: {applied_model.get('name','')} "
                        f"{str(applied_model.get('model_file_sha256',''))[:12]}"
                    ),
                    "model": applied_model,
                    "runtime_reloaded": True,
                })
                return

            if path == "/seer/docking/profile":
                key = str(form.get("robot", "") or "").strip()
                spec = web._specs.get(key)
                target = f"/camera?robot={urllib.parse.quote(key, safe=':')}&refresh=1"
                if spec is None or getattr(spec, "manufacturer", "") != "seer":
                    handler._redirect("/camera?err=" + urllib.parse.quote("unknown SEER AMR"))
                    return
                binding_error = _seer_binding_error(web, key)
                if binding_error:
                    handler._redirect(target + "&err=" + urllib.parse.quote(binding_error))
                    return

                status, _preview_path = _read_camera_docking_status(web, key)
                if str(status.get("status", "") or "").lower() in {"starting", "running"}:
                    handler._redirect(target + "&err=" + urllib.parse.quote("도킹/미리보기 실행 중에는 모델·카메라 설정을 변경할 수 없습니다."))
                    return

                supplied_password = str(form.get("reauth_password", "") or "")
                if not _docking_password_matches(web, supplied_password):
                    try:
                        web._audit(handler, key, "docking-profile:update", "rejected: password re-authentication failed")
                    except Exception:
                        pass
                    handler._redirect(target + "&err=" + urllib.parse.quote("WebUI 로그인 비밀번호가 일치하지 않아 설정을 저장하지 않았습니다."))
                    return

                context = _docking_profile_context(web, key)
                profile_path = context.get("profile_path")
                robot_ip = str(context.get("robot_ip", "") or "").strip()
                if profile_path is None or not robot_ip:
                    handler._redirect(target + "&err=" + urllib.parse.quote("선택한 AMR의 runtime/profile 경로를 확인할 수 없습니다."))
                    return
                existing_profile = context.get("effective_profile") or context.get("profile") or {}
                existing_model = existing_profile.get("robot_model", {}) if isinstance(existing_profile, Mapping) else {}
                if isinstance(existing_model, Mapping) and existing_model.get("model_file_sha256"):
                    # An uploaded .model is authoritative.  Normal profile saves
                    # may change camera extrinsics but cannot silently detach or
                    # override the server-validated model geometry.
                    model_payload = dict(existing_model)
                else:
                    model_payload = {
                        "name": form.get("model_name", ""),
                        "geometry_source": form.get("geometry_source", "WebUI per-IP profile"),
                        "chassis_head_m": form.get("chassis_head_m", ""),
                        "chassis_tail_m": form.get("chassis_tail_m", ""),
                        "chassis_width_m": form.get("chassis_width_m", ""),
                        "rotation_center_x_m": form.get("rotation_center_x_m", ""),
                        "rotation_center_y_m": form.get("rotation_center_y_m", ""),
                        "wheel_radius_m": form.get("wheel_radius_m", ""),
                        "track_width_m": form.get("track_width_m", ""),
                        "reduction_ratio": form.get("reduction_ratio", ""),
                        "motor_max_rpm": form.get("motor_max_rpm", ""),
                    }
                payload = {
                    "schema": 1,
                    "robot_ip": robot_ip,
                    "robot_model": model_payload,
                    "camera": {
                        "serial": form.get("camera_serial", ""),
                        "rotation_deg": form.get("camera_rotation_deg", "0"),
                    },
                    "camera_mount": {
                        "xyz_m": [form.get("camera_x_m", ""), form.get("camera_y_m", ""), form.get("camera_z_m", "")],
                        "rpy_deg": [form.get("camera_roll_deg", ""), form.get("camera_pitch_deg", ""), form.get("camera_yaw_deg", "")],
                    },
                    "docking_limits": {
                        "final_base_wall_distance_m": form.get("final_base_wall_distance_m", "0.72"),
                        "straight_only_entry_gate_enabled": form.get("straight_only_entry_gate_enabled", "true"),
                        "straight_only_entry_wall_distance_m": form.get("straight_only_entry_wall_distance_m", "1.20"),
                    },
                }
                source_user = "?"
                try:
                    source_user = web._auth_user(handler.headers.get("Authorization"))
                except Exception:
                    pass
                try:
                    saved = save_docking_profile(
                        Path(profile_path),
                        payload,
                        expected_robot_ip=robot_ip,
                        updated_by=source_user,
                    )
                except (OSError, ValueError, TimeoutError) as exc:
                    handler._redirect(target + "&err=" + urllib.parse.quote(f"설정 저장 실패: {exc}"))
                    return
                try:
                    model = saved.get("robot_model", {})
                    mount = saved.get("camera_mount", {})
                    web._audit(
                        handler,
                        key,
                        "docking-profile:update",
                        f"ip={robot_ip} model={model.get('name','')} camera_xyz={mount.get('xyz_m',[])} camera_rpy={mount.get('rpy_deg',[])} final_base_wall_m={saved.get('docking_limits',{}).get('final_base_wall_distance_m','')} entry_gate_enabled={saved.get('docking_limits',{}).get('straight_only_entry_gate_enabled','')} entry_gate_wall_m={saved.get('docking_limits',{}).get('straight_only_entry_wall_distance_m','')}",
                    )
                except Exception:
                    pass
                handler._redirect(target + "&msg=" + urllib.parse.quote(f"{robot_ip} 고급 도킹 설정을 저장했습니다. 다음 PREVIEW/LIVE부터 적용됩니다."))
                return
            if path == "/seer/docking/reapproach-settings/save":
                key = str(form.get("robot", "") or "").strip()
                target_url = f"/camera?robot={urllib.parse.quote(key, safe=':')}&refresh=1"
                spec = web._specs.get(key)
                if spec is None or getattr(spec, "manufacturer", "") != "seer":
                    handler._redirect("/camera?err=unknown%20SEER%20AMR")
                    return
                supplied_csrf = str(form.get("csrf_token", "") or "")
                if not supplied_csrf or not hmac.compare_digest(supplied_csrf, str(web._csrf)):
                    handler._redirect(target_url + "&err=CSRF%20token%20mismatch")
                    return
                if not _docking_password_matches(web, str(form.get("reauth_password", "") or "")):
                    handler._redirect(target_url + "&err=" + urllib.parse.quote("WebUI 비밀번호 확인 실패"))
                    return
                binding_error = _seer_binding_error(web, key)
                if binding_error:
                    handler._redirect(target_url + "&err=" + urllib.parse.quote(binding_error))
                    return
                try:
                    status, _ = _read_camera_docking_status(web, key)
                    if str(status.get('status', '') or '').lower() in ('starting', 'running'):
                        raise ValueError('실행 중에는 6번 설정을 변경할 수 없습니다. 종료 후 저장하세요')
                    status_path, _ = _docking_runtime_paths(web, key)
                    if status_path is None:
                        raise ValueError('AMR runtime 디렉터리를 찾을 수 없습니다')
                    from .reapproach_docking import save_settings as save_reapproach_settings
                    result = save_reapproach_settings(Path(status_path).parent,
                        robot_ip=_docking_robot_ip(web, key), trigger_dz_mm=form.get('reapproach_trigger_dz_mm'))
                    web._audit(handler, key, 'docking-reapproach:save', f"trigger_dz_mm={result['trigger_dz_mm']:g}")
                    handler._redirect(target_url + '&msg=' + urllib.parse.quote('6번 복귀 시작 ΔZ 저장 완료. 다음 6번 카메라/SQL/자동충전부터 적용됩니다'))
                except (ValueError, OSError, TypeError) as exc:
                    handler._redirect(target_url + '&err=' + urllib.parse.quote(f'6번 설정 저장 실패: {exc}'))
                return
            if path == "/seer/docking/heading-start/save":
                key = str(form.get("robot", "") or "").strip()
                target_url = f"/camera?robot={urllib.parse.quote(key, safe=':')}&refresh=1"
                spec = web._specs.get(key)
                if spec is None or getattr(spec, "manufacturer", "") != "seer":
                    handler._redirect("/camera?err=unknown%20SEER%20AMR")
                    return
                supplied_csrf = str(form.get("csrf_token", "") or "")
                if not supplied_csrf or not hmac.compare_digest(supplied_csrf, str(web._csrf)):
                    handler._redirect(target_url + "&err=CSRF%20token%20mismatch")
                    return
                if not _docking_password_matches(web, str(form.get("reauth_password", "") or "")):
                    handler._redirect(target_url + "&err=" + urllib.parse.quote("WebUI 비밀번호 확인 실패"))
                    return
                binding_error = _seer_binding_error(web, key)
                if binding_error:
                    handler._redirect(target_url + "&err=" + urllib.parse.quote(binding_error))
                    return
                try:
                    status, _ = _read_camera_docking_status(web, key)
                    if str(status.get('status', '') or '').lower() in ('starting', 'running'):
                        raise ValueError('실행 중에는 7번 설정을 변경할 수 없습니다. 종료 후 저장하세요')
                    status_path, _ = _docking_runtime_paths(web, key)
                    if status_path is None:
                        raise ValueError('AMR runtime 디렉터리를 찾을 수 없습니다')
                    from .heading_docking import save_settings as save_heading_settings
                    result = save_heading_settings(Path(status_path).parent, robot_ip=_docking_robot_ip(web, key),
                        heading_deg=form.get("heading_deg"), speed_deg_s=form.get("speed_deg_s"), tolerance_deg=form.get("tolerance_deg"))
                    web._audit(handler, key, 'docking-heading-start:save', str(result))
                    handler._redirect(target_url + '&msg=' + urllib.parse.quote('7번 시작각 저장 완료. 다음 7번 카메라/SQL/자동충전부터 적용됩니다'))
                except (ValueError, OSError, TypeError) as exc:
                    handler._redirect(target_url + '&err=' + urllib.parse.quote(f'7번 설정 저장 실패: {exc}'))
                return
            if path == "/seer/docking/marker-tolerance/save":
                key = str(form.get("robot", "") or "").strip()
                target_url = f"/camera?robot={urllib.parse.quote(key, safe=':')}&refresh=1"
                spec = web._specs.get(key)
                if spec is None or getattr(spec, "manufacturer", "") != "seer":
                    handler._redirect("/camera?err=unknown%20SEER%20AMR")
                    return
                supplied_csrf = str(form.get("csrf_token", "") or "")
                if not supplied_csrf or not hmac.compare_digest(supplied_csrf, str(web._csrf)):
                    handler._redirect(target_url + "&err=CSRF%20token%20mismatch")
                    return
                if not _docking_password_matches(web, str(form.get("reauth_password", "") or "")):
                    handler._redirect(target_url + "&err=" + urllib.parse.quote("WebUI 비밀번호 확인 실패"))
                    return
                binding_error = _seer_binding_error(web, key)
                if binding_error:
                    handler._redirect(target_url + "&err=" + urllib.parse.quote(binding_error))
                    return
                try:
                    status, _ = _read_camera_docking_status(web, key)
                    if str(status.get('status', '') or '').lower() in ('starting', 'running'):
                        raise ValueError('도킹/PREVIEW 실행 중에는 허용오차를 변경할 수 없습니다. 종료 후 저장하세요')
                    status_path, _ = _docking_runtime_paths(web, key)
                    if status_path is None:
                        raise ValueError('AMR runtime 디렉터리를 찾을 수 없습니다')
                    result = save_marker_tolerances(
                        Path(status_path).parent,
                        robot_ip=_docking_robot_ip(web, key),
                        x_tolerance_mm=form.get('x_tolerance_mm'),
                        z_tolerance_mm=form.get('z_tolerance_mm'),
                        yaw_tolerance_deg=form.get('yaw_tolerance_deg'),
                        final_approach_speed_mm_s=form.get('final_approach_speed_mm_s', 5.0))
                    web._audit(handler, key, 'docking-marker-tolerance:save',
                               f"X={result['x_tolerance_m']*1000:g}mm Z={result['z_tolerance_m']*1000:g}mm yaw={result['yaw_tolerance_deg']:g}deg final_speed={result['final_approach_speed_mps']*1000:g}mm/s")
                    handler._redirect(target_url + '&msg=' + urllib.parse.quote(
                        '마커 도킹 허용오차·최종 전진 속도 저장 완료. 다음 marker LIVE부터 적용됩니다'))
                except (ValueError, OSError, TypeError) as exc:
                    handler._redirect(target_url + '&err=' + urllib.parse.quote(f'허용오차 저장 실패: {exc}'))
                return
            if path == "/seer/docking/mode-selection":
                key = str(form.get("robot", "") or "").strip()
                target_url = f"/camera?robot={urllib.parse.quote(key, safe=':')}&refresh=1"
                spec = web._specs.get(key)
                if spec is None or getattr(spec, "manufacturer", "") != "seer":
                    handler._redirect("/camera?err=unknown%20SEER%20AMR")
                    return
                supplied_csrf = str(form.get("csrf_token", "") or "")
                if not supplied_csrf or not hmac.compare_digest(supplied_csrf, str(web._csrf)):
                    handler._redirect(target_url + "&err=CSRF%20token%20mismatch")
                    return
                binding_error = _seer_binding_error(web, key)
                if binding_error:
                    handler._redirect(target_url + "&err=" + urllib.parse.quote(binding_error))
                    return
                try:
                    from .camera_mode_selection import save_selection
                    status_path, _ = _docking_runtime_paths(web, key)
                    if status_path is None:
                        raise ValueError('AMR runtime 디렉터리 없음')
                    selection = save_selection(Path(status_path).parent, robot_ip=_docking_robot_ip(web, key),
                        preview_target_mode=form.get('preview_target_mode'), live_dock_mode=form.get('live_dock_mode'))
                    handler._json(200, dict(ok=True, selection=selection))
                except (ValueError, OSError, TypeError, TimeoutError) as exc:
                    handler._json(400, dict(ok=False, error=str(exc)))
                return
            if path == "/seer/docking/marker-target/save":
                key = str(form.get("robot", "") or "").strip()
                target_url = f"/camera?robot={urllib.parse.quote(key, safe=':')}&refresh=1"
                wants_json = "application/json" in str(getattr(handler, "headers", {}).get("Accept", "")).lower()

                def reject(message, code=409):
                    if wants_json:
                        handler._json(code, dict(ok=False, error=message))
                    else:
                        handler._redirect(target_url + "&err=" + urllib.parse.quote(message))

                spec = web._specs.get(key)
                if spec is None or getattr(spec, "manufacturer", "") != "seer":
                    reject("unknown SEER AMR", 404)
                    return
                supplied_csrf = str(form.get("csrf_token", "") or "")
                if not supplied_csrf or not hmac.compare_digest(supplied_csrf, str(web._csrf)):
                    reject("CSRF token mismatch", 403)
                    return
                if not _docking_password_matches(web, str(form.get("reauth_password", "") or "")):
                    reject("웹UI 비밀번호 재확인 실패", 403)
                    return
                binding_error = _seer_binding_error(web, key)
                if binding_error:
                    reject(binding_error)
                    return
                try:
                    status, _preview = _read_camera_docking_status(web, key)
                    if status.get("status") != "running" or status.get("run_mode") != "PREVIEW":
                        raise ValueError("PREVIEW가 현재 실행 중이어야 합니다. LIVE에서는 저장하지 않습니다")
                    target_mode = str(form.get("marker_target_mode") or "").strip().lower()
                    if target_mode not in marker_target_labels:
                        raise ValueError("잘못된 정답 마커 도킹 방식")
                    if status.get("marker_target_mode") != target_mode:
                        raise ValueError("현재 미리보기와 저장 대상이 다릅니다. 선택한 방식의 프레임을 기다려 주세요")
                    from .camera_mode_selection import fresh_age, load_selection, save_selection
                    if status.get("preview_target_switch_pending") or status.get("telemetry_source") != "preview-frame":
                        raise ValueError("선택한 정답의 새 미리보기 프레임을 기다려 주세요")
                    if not fresh_age(status.get("age_sec")):
                        raise ValueError("카메라 상태가 오래되었습니다")
                    if not fresh_age(status.get("frame_age_sec")):
                        raise ValueError("최근 카메라 프레임을 확인할 수 없습니다")
                    capture = status.get("marker_target_capture")
                    if not status.get("marker_target_frame_valid") or status.get("tag_display_held"):
                        raise ValueError("현재 프레임에서 유효한 ArUco PnP 자세가 필요합니다 (재투영/각도/거리 확인)")
                    if not isinstance(capture, Mapping) or not capture.get("stable"):
                        reason = "정답 후보 프레임 부족"
                        if isinstance(capture, Mapping):
                            reason = ("PnP 측정 안정 대기: "
                                      f"{capture.get('samples', 0)}프레임, "
                                      f"X 폭 {float(capture.get('spread_x_mm', 0)):.2f}mm, "
                                      f"Z 폭 {float(capture.get('spread_z_mm', 0)):.2f}mm, "
                                      f"각도 폭 {float(capture.get('spread_yaw_deg', 0)):.2f}° "
                                      "(기준: 15프레임, X/Z 2mm, 각도 0.5°)")
                        raise ValueError(reason)
                    m_status_path, _ = _docking_runtime_paths(web, key)
                    if m_status_path is None:
                        raise ValueError("AMR runtime 디렉터리 없음")
                    runtime_dir = Path(m_status_path).parent
                    robot_ip = _docking_robot_ip(web, key)
                    revision = str(status.get("preview_selection_revision") or "")
                    if wants_json and (str(form.get("preview_session_id") or "") != status.get("session_id")
                                       or str(form.get("preview_selection_revision") or "") != revision):
                        raise ValueError("저장 요청 중 미리보기가 바뀌었습니다. 화면 확인 후 다시 저장하세요")
                    selection = load_selection(runtime_dir, robot_ip=robot_ip)
                    if selection["preview_revision"] != revision or (revision and selection["preview_target_mode"] != target_mode):
                        raise ValueError("선택한 정답의 새 미리보기 프레임을 기다려 주세요")
                    profile_ctx = _docking_profile_context(web, key)
                    effective = profile_ctx["effective"]
                    cam = effective.get("camera", {})
                    target_path = marker_target_path(runtime_dir, dock_mode=target_mode)
                    result = save_marker_target_capture(
                        target_path, capture, robot_ip=robot_ip,
                        tag_id=int(effective.get("tag_id", 4)),
                        marker_dictionary=str(effective.get("marker_dictionary", "DICT_4X4_50")),
                        camera_serial=str(cam.get("serial", "") or ""),
                        camera_mount=effective.get("camera_mount", {}),
                        camera_rotation_deg=int(cam.get("rotation_deg", 0) or 0),
                        tag_size_m=float(effective.get("tag_size_m", 0.04)),
                    )
                    if not wants_json and not revision:
                        save_selection(runtime_dir, robot_ip=robot_ip, preview_target_mode=target_mode)
                    web._audit(handler, key, "docking-marker-target:save", f"mode={target_mode} tag={result['tag_id']} X={result['x_m']:.6f} Z={result['z_m']:.6f} yaw={result['yaw_deg']:.3f}")
                    message = f"{marker_target_labels[target_mode]} 정답 마커 저장 완료"
                    if wants_json:
                        handler._json(200, dict(ok=True, mode=target_mode, message=message,
                                                saved_text=_saved_marker_text(target_mode, result, target_path)))
                    else:
                        handler._redirect(target_url + "&msg=" + urllib.parse.quote(message))
                except (OSError, ValueError, TypeError, KeyError, TimeoutError) as exc:
                    reject(f"정답 마커 저장 실패: {exc}")
                return
            if path == "/seer/docking/action":
                key = str(form.get("robot", "") or "").strip()
                action_type = str(form.get("action_type", "") or "").strip()
                allowed = {"seerCameraDockPreview", "seerCameraDock", "seerCancelActiveAction"}
                spec = web._specs.get(key)
                target = f"/camera?robot={urllib.parse.quote(key, safe=':')}&refresh=1"
                if spec is None or getattr(spec, "manufacturer", "") != "seer":
                    handler._redirect("/camera?err=" + urllib.parse.quote("unknown SEER AMR"))
                    return
                if action_type not in allowed:
                    handler._redirect(target + "&err=" + urllib.parse.quote("unsupported Camera Docking action"))
                    return
                binding_error = _seer_binding_error(web, key)
                if binding_error:
                    handler._redirect(target + "&err=" + urllib.parse.quote(binding_error))
                    return
                forwarded = dict(form)
                forwarded["action_type"] = action_type
                if action_type == "seerCameraDockPreview":
                    preview_mode = str(form.get("marker_target_mode", "marker") or "marker").strip().lower()
                    if preview_mode not in {"marker", "marker_charge_creep", "marker_pin_insert", "marker_two_stage", "marker_two_stage_final", "marker_reapproach"}:
                        handler._redirect(target + "&err=" + urllib.parse.quote("지원하지 않는 미리보기 정답 방식"))
                        return
                    from .camera_mode_selection import save_selection
                    selection_path, _ = _docking_runtime_paths(web, key)
                    if selection_path is None:
                        handler._redirect(target + "&err=" + urllib.parse.quote("AMR runtime 디렉터리 없음"))
                        return
                    try:
                        selected = save_selection(Path(selection_path).parent, robot_ip=_docking_robot_ip(web, key), preview_target_mode=preview_mode)
                    except (OSError, ValueError, TimeoutError) as exc:
                        handler._redirect(target + "&err=" + urllib.parse.quote(f"미리보기 선택 저장 실패: {exc}"))
                        return
                    forwarded["preview_selection_revision"] = selected["preview_revision"]
                    forwarded["replace_preview"] = True
                    forwarded["marker_target_mode"] = preview_mode
                if action_type == "seerCameraDock":
                    dock_mode = str(form.get("dock_mode", "classic") or "classic").lower().strip()
                    if dock_mode not in {"classic", "marker", "marker_charge_creep", "marker_pin_insert", "marker_two_stage", "marker_reapproach", "marker_heading_align"}:
                        handler._redirect(target + "&err=" + urllib.parse.quote("지원하지 않는 도킹 방식"))
                        return
                    from .camera_mode_selection import save_selection
                    selection_path, _ = _docking_runtime_paths(web, key)
                    if selection_path is not None:
                        try:
                            save_selection(Path(selection_path).parent, robot_ip=_docking_robot_ip(web, key), live_dock_mode=dock_mode)
                        except (OSError, ValueError, TimeoutError) as exc:
                            handler._redirect(target + "&err=" + urllib.parse.quote(f"도킹 방식 선택 저장 실패: {exc}"))
                            return
                    forwarded["dock_mode"] = dock_mode
                    if dock_mode in ("marker_charge_creep", "marker_pin_insert", "marker_two_stage", "marker_reapproach", "marker_heading_align"):
                        try:
                            forwarded["post_charge_push_speed_mps"] = _post_charge_push_speed_from_form(form)
                            forwarded["post_charge_target_dz_mm"] = _post_charge_target_dz_from_form(form)
                            forwarded.pop("post_charge_push_speed_mmps", None)
                        except (ValueError, TypeError) as exc:
                            handler._redirect(target + "&err=" + urllib.parse.quote(str(exc)))
                            return
                forwarded["return_to"] = target
                # Do not overwrite Adapter-owned runtime status before the
                # action has actually been accepted.  In particular, a LIVE
                # click while PREVIEW owns the camera must keep the real PREVIEW
                # heartbeat visible until the Adapter performs the handoff.
                web._post_action(handler, key, forwarded)
                return
            if path == "/recipe-builder/action":
                robot_key = str(form.get("robot", "") or "").strip()
                action_type = str(form.get("action_type", "") or "").strip()
                start_trace_id = str(form.get("start_trace_id", "") or "").strip()
                confirmed = str(form.get("confirm", "") or "").lower() in {"1", "true", "on", "yes"}
                if not confirmed:
                    handler._json(400, {"ok": False, "error": "실행 확인이 필요합니다."})
                    return
                source_user = "seer"
                try:
                    source_user = web._auth_user(handler.headers.get("Authorization"))
                except Exception:
                    pass
                action_parameters = (
                    {"_seer_start_trace_id": start_trace_id}
                    if start_trace_id
                    else None
                )
                delivered, message = _send_selected_builder_action(
                    web,
                    robot_key,
                    action_type,
                    source_user=source_user,
                    parameters=action_parameters,
                )
                try:
                    web._audit(
                        handler,
                        robot_key,
                        f"builder:{action_type}",
                        f"delivered={delivered} {message}",
                    )
                except Exception:
                    pass
                handler._json(
                    200 if delivered else 409,
                    {
                        "ok": bool(delivered),
                        "message": message if delivered else "",
                        "error": "" if delivered else message,
                        "robot": robot_key,
                        "action_type": action_type,
                        "start_trace_id": start_trace_id,
                    },
                )
                return
            if path == "/seer/map-refresh":
                key = str(form.get("key", "") or "").strip()
                spec = web._specs.get(key)
                target = f"/adapter/{urllib.parse.quote(key, safe=':')}"
                if spec is None or getattr(spec, "manufacturer", "") != "seer":
                    handler._redirect("/?err=" + urllib.parse.quote("unknown SEER AMR"))
                    return
                binding_error = _seer_binding_error(web, key)
                if binding_error:
                    handler._redirect(target + "?err=" + urllib.parse.quote(binding_error))
                    return
                trace = getattr(web, "_seer_vda_traces", {}).get(key)
                sender = getattr(web, "_seer_vda_senders", {}).get(key)
                view = _SEER_MAP_VIEWS.get(key, {})
                cache_path = view.get("cache_path")
                before_mtime = None
                if cache_path is not None:
                    try:
                        before_mtime = Path(cache_path).stat().st_mtime_ns
                    except OSError:
                        pass
                if trace is None or sender is None:
                    handler._redirect(target + "?err=" + urllib.parse.quote("SEER map refresh transport unavailable"))
                    return
                payload = trace.factory.instant_action("seerRefreshMap")
                delivered, message = sender.send(
                    payload,
                    {"source_user": "webui", "confirmed": False, "created_at": time.time()},
                )
                if not delivered:
                    handler._redirect(target + "?err=" + urllib.parse.quote(message))
                    return
                refreshed = False
                if cache_path is not None:
                    deadline = time.monotonic() + 35.0
                    while time.monotonic() < deadline:
                        try:
                            current_mtime = Path(cache_path).stat().st_mtime_ns
                        except OSError:
                            current_mtime = None
                        if current_mtime is not None and (before_mtime is None or current_mtime > before_mtime):
                            refreshed = True
                            break
                        time.sleep(0.1)
                if refreshed:
                    suffix = "맵 최신화 완료"
                    handler._redirect(target + "?msg=" + urllib.parse.quote(suffix))
                else:
                    suffix = "맵 다운로드가 아직 완료되지 않았습니다. Adapter 로그의 SEER MAP DOWNLOAD RETRY를 확인하세요."
                    handler._redirect(target + "?err=" + urllib.parse.quote(suffix))
                return
            if path == "/seer/nickname":
                from dataclasses import replace

                key = str(form.get("key", "") or "").strip()
                nickname = str(form.get("nickname", "") or "").strip()[:40]
                spec = web._specs.get(key)
                if spec is None or getattr(spec, "manufacturer", "") != "seer":
                    handler._redirect(
                        "/?err=" + urllib.parse.quote("unknown SEER AMR")
                    )
                    return
                ip = str(getattr(spec, "vehicle_host", "") or "").strip()
                if not ip:
                    handler._redirect(
                        "/?err=" + urllib.parse.quote("AMR IP를 확인할 수 없습니다")
                    )
                    return
                if not nickname:
                    nickname = f"SEER {getattr(spec, 'serial', ip)}"
                path_obj = getattr(web, "_seer_nickname_path", None)
                nicknames = dict(getattr(web, "_seer_nicknames", {}) or {})
                nicknames[ip] = nickname
                if path_obj is not None:
                    _save_amr_nicknames(Path(path_obj), nicknames)
                web._seer_nicknames = nicknames
                web._specs[key] = replace(spec, display_name=nickname)
                handler._redirect(
                    "/?msg="
                    + urllib.parse.quote(f"{ip} 닉네임 저장: {nickname}")
                )
                return
            parts = path.strip("/").split("/")
            if len(parts) == 3 and parts[0] == "adapter" and parts[2] in {"action", "manual"}:
                # Fleet adapter keys contain a colon (``seer:SERIAL``). Browsers
                # are allowed to percent-encode that path segment, while the
                # shared (13) WebUI dispatcher looks keys up literally. Decode
                # here so the selected AMR always resolves to its own sender.
                key_for_binding = urllib.parse.unquote(parts[1])
                binding_error = _seer_binding_error(web, key_for_binding)
                if binding_error:
                    target = f"/adapter/{urllib.parse.quote(key_for_binding, safe=':')}"
                    handler._redirect(target + "?err=" + urllib.parse.quote(binding_error))
                    return
                if parts[2] == "action" and form.get("action_type") == "seerStartCharging":
                    charge_spec = web._specs.get(key_for_binding)
                    if getattr(charge_spec, "manufacturer", "") == "seer":
                        return web._post_action(handler, key_for_binding, form)
                if parts[2] == "manual" and key_for_binding != parts[1]:
                    manual_spec = web._specs.get(key_for_binding)
                    if manual_spec is not None and getattr(manual_spec, "manufacturer", "") == "seer":
                        return web._post_manual(handler, key_for_binding, form)
            if (
                len(parts) == 3
                and parts[0] == "adapter"
                and parts[2] == "action"
                and str(form.get("action_type", "") or "") == "vdaOrderRoute"
            ):
                key = urllib.parse.unquote(parts[1])
                spec = web._specs.get(key)
                if spec is None or getattr(spec, "manufacturer", "") != "seer":
                    return original_dispatch_post(web, handler, form)

                # Named path navigation is emitted as a normal VDA5050 /order.
                # Free/reentry remain vendor instantActions because the unchanged
                # real-SEER order handler resolves named nodes rather than arbitrary
                # coordinate-only nodes.
                mode = str(form.get("navigation_mode", "path") or "path").strip().lower()
                if mode != "path":
                    return original_dispatch_post(web, handler, form)

                target = f"/adapter/{urllib.parse.quote(key, safe=':')}"
                return_to = str(form.get("return_to", "") or "").strip()
                if return_to.startswith("/") and not return_to.startswith("//"):
                    target = return_to
                separator = "&" if "?" in target else "?"
                if str(form.get("confirm", "") or "").lower() not in {
                    "1", "true", "on", "yes"
                }:
                    web._audit(handler, key, "order:seerPathNav", "rejected:unconfirmed")
                    handler._redirect(
                        target + separator + "err="
                        + urllib.parse.quote("VDA5050 order 실행 확인이 필요합니다")
                    )
                    return

                try:
                    target_id = str(form.get("id", "") or "").strip()
                    if not target_id:
                        raise ValueError("target node id is required")

                    raw_route = str(form.get("route_points", "") or "").strip()
                    route_points = []
                    if raw_route:
                        try:
                            decoded = json.loads(raw_route)
                            if not isinstance(decoded, list):
                                raise ValueError("route_points JSON must be an array")
                            route_points = [
                                str(value).strip()
                                for value in decoded
                                if str(value).strip()
                            ]
                        except json.JSONDecodeError:
                            route_points = [
                                token.strip()
                                for token in raw_route.replace("→", ",").split(",")
                                if token.strip()
                            ]
                    if not route_points:
                        source_id = str(form.get("source_id", "") or "").strip()
                        route_points = (
                            [source_id, target_id]
                            if source_id
                            and source_id != "SELF_POSITION"
                            and source_id != target_id
                            else [target_id]
                        )
                    if route_points[-1] != target_id:
                        raise ValueError(
                            f"route_points final node {route_points[-1]!r} does not match target {target_id!r}"
                        )

                    view = _SEER_MAP_VIEWS.get(key, {})
                    cache_path = view.get("cache_path")
                    position_unit = str(view.get("position_unit", "mm"))
                    orientation_unit = str(view.get("orientation_unit", "deg"))
                    model = read_map_cache(cache_path) if cache_path is not None else None
                    map_id = str(
                        model.get("map_name", "") if isinstance(model, dict) else ""
                    )

                    trace = getattr(web, "_seer_vda_traces", {}).get(key)
                    sender = getattr(web, "_seer_vda_senders", {}).get(key)
                    if trace is None or sender is None:
                        raise RuntimeError("SEER VDA5050 command transport is unavailable")

                    delay = float(form.get("waypoint_delay_sec", 0) or 0)
                    if delay < 0 or delay > 3600:
                        raise ValueError("waypoint_delay_sec must be between 0 and 3600")

                    binding = (getattr(web, "_seer_member_bindings", {}) or {}).get(key, {}) or {}
                    post_push_enabled = bool(binding.get("post_push_path_nav_enabled", False))
                    post_push_distance_mm = float(binding.get("post_push_distance_mm", 20.0) or 20.0)
                    post_push_speed_mps = float(binding.get("post_push_speed_mps", 0.02) or 0.02)
                    if post_push_enabled:
                        if not 1.0 <= post_push_distance_mm <= 200.0:
                            raise ValueError("CP 추가 전진 거리는 1~200 mm여야 합니다")
                        if not 0.005 <= post_push_speed_mps <= 0.1:
                            raise ValueError("CP 추가 전진 속도는 0.005~0.1 m/s여야 합니다")
                        is_charge_point = False
                        if isinstance(model, dict):
                            for item in model.get("advanced_points", []):
                                if not isinstance(item, dict):
                                    continue
                                if str(item.get("name", "") or "").strip() != target_id:
                                    continue
                                klass = str(item.get("class", "") or "").strip().lower()
                                is_charge_point = klass == "chargepoint" or "charge" in klass
                                break
                        if not is_charge_point and target_id.upper().startswith("CP"):
                            is_charge_point = True
                        if not is_charge_point:
                            raise ValueError("추가 전진은 ChargePoint(CP) 목적지에서만 사용할 수 있습니다")

                    node_actions = {}
                    if delay > 0 and len(route_points) > 2:
                        for node_id in route_points[1:-1]:
                            node_actions[node_id] = [
                                build_vda_action(
                                    "seerWait",
                                    {"seconds": delay},
                                    action_id=trace.factory.next_action_id("seerWait"),
                                    blocking_type="HARD",
                                )
                            ]
                    if post_push_enabled:
                        node_actions.setdefault(target_id, []).append(
                            build_vda_action(
                                "seerMoveStraightMM",
                                {
                                    "distance_mm": post_push_distance_mm,
                                    "speed_mps": post_push_speed_mps,
                                },
                                action_id=trace.factory.next_action_id("seerMoveStraightMM"),
                                blocking_type="HARD",
                            )
                        )

                    requested_order_id = str(form.get("order_id", "") or "").strip()
                    order_id = requested_order_id or trace.factory.next_order_id("PathNav")
                    print(
                        "[SEER WEBUI ROUTE TARGET] "
                        f"key={key} ip={getattr(spec, 'vehicle_host', '')} "
                        f"serial={getattr(spec, 'serial', '')} "
                        f"ipc={binding.get('control_ipc_port', '-')} "
                        f"map={cache_path}"
                    )
                    payload = build_route_order(
                        trace.factory,
                        order_id=order_id,
                        route_points=route_points,
                        map_cache_path=cache_path,
                        position_unit=position_unit,
                        orientation_unit=orientation_unit,
                        map_id=map_id,
                        node_actions=node_actions,
                    )
                    if str(payload.get("serialNumber", "") or "") != str(getattr(spec, "serial", "") or ""):
                        raise RuntimeError("VDA5050 route serialNumber does not match selected AMR")
                    if post_push_enabled:
                        arm_payload = trace.factory.instant_action(
                            "seerCpPostPushArm",
                            {"target_id": target_id},
                            blocking_type="HARD",
                        )
                        arm_ok, arm_message = sender.send(
                            arm_payload,
                            {
                                "source_user": "webui",
                                "confirmed": True,
                                "source": "path-nav-post-push-arm",
                            },
                        )
                        if not arm_ok:
                            raise RuntimeError(f"CP 추가 전진 준비 실패: {arm_message}")
                    delivered, delivery_message = sender.send_order(
                        payload,
                        {
                            "source_user": "webui",
                            "confirmed": True,
                            "source": "path-nav",
                        },
                    )
                    if not delivered:
                        raise RuntimeError(delivery_message)
                    if len(route_points) > 1:
                        active_path = view.get("active_route_path")
                        if active_path is not None:
                            write_active_route(
                                Path(active_path),
                                route_points,
                                order_id=str(payload.get("orderId", "") or ""),
                            )
                    web._audit(
                        handler,
                        key,
                        "order:seerPathNav",
                        f"delivered=True nodes={len(payload['nodes'])} edges={len(payload['edges'])}",
                    )
                    transport_label = "Local VDA5050" if sender.mode == "local" else "FMS MQTT"
                    message = (
                        f"VDA5050 order {payload['orderId']} {transport_label} 전달 완료 · "
                        f"nodes={len(payload['nodes'])} edges={len(payload['edges'])}"
                    )
                    if node_actions:
                        message += f" · nodeActions={sum(len(v) for v in node_actions.values())}"
                    if post_push_enabled:
                        message += (
                            f" · CP 추가전진 {post_push_distance_mm:g} mm "
                            f"@ {post_push_speed_mps:g} m/s"
                        )
                    handler._redirect(
                        target + separator + "msg=" + urllib.parse.quote(message)
                    )
                except (ValueError, OSError, RuntimeError, ConnectionError, TypeError) as exc:
                    web._audit(handler, key, "order:seerPathNav", f"rejected:{exc}")
                    handler._redirect(
                        target + separator + "err=" + urllib.parse.quote(str(exc))
                    )
                return

            if path == "/vda5050":
                robot_key = str(form.get("robot", "") or "")
                target = f"/vda5050?robot={urllib.parse.quote(robot_key, safe=':')}"
                traces = getattr(web, "_seer_vda_traces", {})
                trace = traces.get(robot_key)
                if trace is None:
                    handler._redirect(
                        target + "&err=" + urllib.parse.quote("unknown SEER AMR")
                    )
                    return
                operation = str(form.get("operation", "publish") or "publish").strip().lower()
                if operation == "set_transport":
                    sender = getattr(web, "_seer_vda_senders", {}).get(robot_key)
                    if sender is None:
                        handler._redirect(
                            target + "&err=" + urllib.parse.quote("SEER VDA5050 sender unavailable")
                        )
                        return
                    try:
                        mode = sender.set_mode(str(form.get("transport", "mqtt") or "mqtt"))
                        label = "Local VDA5050" if mode == "local" else "FMS MQTT"
                        handler._redirect(
                            target + "&msg=" + urllib.parse.quote(f"WebUI 명령 전송 모드: {label}")
                        )
                    except ValueError as exc:
                        handler._redirect(target + "&err=" + urllib.parse.quote(str(exc)))
                    return
                if str(form.get("confirm", "")).lower() not in {
                    "1", "true", "on", "yes"
                }:
                    handler._redirect(
                        target + "&err=" + urllib.parse.quote("실제 MQTT 발행 확인이 필요합니다")
                    )
                    return
                try:
                    payload = json.loads(str(form.get("payload", "") or ""))
                    if not isinstance(payload, dict):
                        raise ValueError("JSON root must be an object")
                    suffix = str(form.get("topic", "") or "")
                    published = trace.publish_test(suffix, payload)
                    action = ""
                    if suffix == "instantActions":
                        actions = published.get("actions", [])
                        if actions and isinstance(actions[0], dict):
                            action = f" · {actions[0].get('actionType', '')}"
                    message = f"{suffix}{action} MQTT 발행 완료"
                    handler._redirect(
                        target + "&msg=" + urllib.parse.quote(message)
                    )
                except (ValueError, OSError, RuntimeError, ConnectionError) as exc:
                    handler._redirect(
                        target + "&err=" + urllib.parse.quote(str(exc))
                    )
                return
            if path != "/recipe-builder":
                return original_dispatch_post(web, handler, form)

            ajax_builder = str(form.get("ajax", "") or "").lower() in {"1", "true", "on", "yes"}
            builder_robot = str(form.get("robot", "") or "").strip()

            def builder_reply(*, ok: str = "", error: str = "", recipe_name: str = ""):
                if ajax_builder:
                    status = 200 if ok else 400
                    handler._json(
                        status,
                        {
                            "ok": bool(ok),
                            "message": str(ok or ""),
                            "error": str(error or ""),
                            "recipe_name": str(recipe_name or ""),
                            "robot": builder_robot,
                        },
                    )
                    return
                query = {"msg": ok} if ok else {"err": error}
                if recipe_name:
                    query["edit"] = recipe_name
                if builder_robot:
                    query["robot"] = builder_robot
                handler._redirect("/recipe-builder?" + urllib.parse.urlencode(query))

            recipe_paths = getattr(web, "_seer_recipe_paths", {}) or {}
            validators = getattr(web, "_seer_recipe_validators", {}) or {}
            appliers = getattr(web, "_seer_recipe_appliers", {}) or {}
            if recipe_paths and not builder_robot:
                builder_reply(error="Recipe를 저장/삭제할 AMR을 먼저 선택하세요")
                return
            recipes_path = recipe_paths.get(builder_robot) or getattr(web, "_seer_recipes_path", None)
            validator = validators.get(builder_robot) or getattr(web, "_seer_validate_recipe", None)
            applier = appliers.get(builder_robot) or getattr(web, "_seer_apply_recipe", None)
            if recipes_path is None or not callable(validator) or not callable(applier):
                builder_reply(error="선택한 AMR의 Block Builder가 초기화되지 않았습니다")
                return
            try:
                operation = str(form.get("operation", "save") or "save")
                if operation == "delete":
                    name = delete_recipe(
                        Path(recipes_path),
                        str(form.get("recipe_name", "") or ""),
                        validate=validator,
                    )
                    ok, message = applier()
                    if not ok:
                        builder_reply(
                            error=f"{name} 삭제 완료, Adapter 적용 실패: {message}",
                        )
                        return
                    builder_reply(
                        ok=f"{name} 삭제·적용 완료 · {message}",
                    )
                    return
                if operation != "save":
                    raise RecipeBuilderError("지원하지 않는 Block Builder 작업입니다")
                recipe = save_recipe(
                    Path(recipes_path),
                    str(form.get("definition", "")),
                    original_name=(
                        str(form.get("original_recipe_name", "") or "").strip()
                        or None
                    ),
                    validate=validator,
                )
                ok, message = applier()
                if not ok:
                    builder_reply(
                        error=f"{recipe['name']} 저장 완료, Adapter 적용 실패: {message}",
                        recipe_name=recipe["name"],
                    )
                    return
                variables = ", ".join(recipe.get("variables", ())) or "없음"
                builder_reply(
                    ok=f"{recipe['name']} 저장·적용 완료 · 실행 변수: {variables} · {message}",
                    recipe_name=recipe["name"],
                )
            except (OSError, RecipeBuilderError, ValueError) as exc:
                builder_reply(error=str(exc))

        def adapter_detail_page(spec, *args, **kwargs):
            render_spec = spec
            if getattr(spec, "manufacturer", "") == "seer":
                # The dashboard AppShell brand uses spec.display_name.  Render a
                # presentation-only copy so nickname changes are reflected as
                # "nickname - IP" without changing routing keys or VDA identity.
                render_spec = replace(spec, display_name=_seer_nickname_ip_label(spec))
            output = original_detail_page(render_spec, *args, **kwargs)
            if getattr(spec, "manufacturer", "") != "seer":
                return output
            from .motor_recovery_ui import render_panel, SCRIPT as motor_script
            view = _SEER_MAP_VIEWS.get(spec.key, {})
            controller_path = view.get('controller_status_path')
            if controller_path is not None:
                snapshot = read_controller_status_cache(controller_path) or {}
                csrf = kwargs.get('csrf', args[3] if len(args) > 3 else '')
                panel = render_panel(key=spec.key, runtime=Path(controller_path).parent,
                    robot_ip=view.get('vehicle_ip') or 'simulator', csrf=csrf, status=snapshot)
                output = output.replace('<main class="page" id="content">',
                    '<main class="page" id="content">'+panel, 1)
                output = output.replace('</body>', motor_script+'</body>', 1)
            output = (
                output.replace(
                    "MQTT live snapshot",
                    "SEER live state · local IPC",
                    1,
                )
                .replace(
                    "최근 adapter state payload 기준 운영 판단 값.",
                    "SEER TCP 상태를 Adapter가 1초마다 기록한 로컬 상태입니다. FMS MQTT와 독립적으로 갱신됩니다.",
                    1,
                )
                .replace("<td>MQTT broker</td>", "<td>FMS MQTT broker</td>", 1)
                .replace("<td>MQTT prefix</td>", "<td>FMS MQTT prefix</td>", 1)
            )
            # The three colored operational buttons occupy the first row.
            # Factsheet is intentionally less frequent and begins row two.
            output = output.replace(
                '<form id="act-factsheetRequest" class="action-card"',
                '<span class="seer-vehicle-action-break" aria-hidden="true"></span>'
                '<form id="act-factsheetRequest" class="action-card"',
                1,
            )
            return _decorate_seer_adapter_navigation(
                render, output, spec, current="dashboard"
            )

        def card_action_form(spec_key, action, csrf, return_to=""):
            action_type = str(getattr(action, "action_type", "") or "")
            if action_type in {"seerJackLoad", "seerJackUnload"}:
                # Render Jack as one stateful Vehicle action.  Keep both action
                # types in the VDA5050 capability list, but suppress the second
                # card and choose Load/Unload from the last controller-confirmed
                # Jack task plus the definitive DI2 lower-limit input.
                if action_type == "seerJackUnload":
                    return ""

                view = _SEER_MAP_VIEWS.get(spec_key, {})
                controller_state = (
                    read_controller_status_cache(view.get("controller_status_path"))
                    if view.get("controller_status_path") is not None else None
                )
                jack_supported = (
                    controller_state.get("jack_supported")
                    if isinstance(controller_state, dict) else None
                )
                model = (
                    str(controller_state.get("robot_model", "") or "").strip()
                    if isinstance(controller_state, dict) else ""
                )
                model_loaded = (
                    bool(controller_state.get("robot_model_loaded", False))
                    if isinstance(controller_state, dict) else False
                )
                model_error = (
                    str(controller_state.get("robot_model_query_error", "") or "").strip()
                    if isinstance(controller_state, dict) else ""
                )
                capability_reason = (
                    str(controller_state.get("jack_capability_reason", "") or "").strip()
                    if isinstance(controller_state, dict) else ""
                )
                model_html = (
                    f' · robot.model: {render.esc(model)}' if model else ""
                )
                if jack_supported is not True:
                    if jack_supported is False:
                        status_text = capability_reason or "이 AMR은 Jack 미지원"
                        button_text = "Jack 미지원"
                    elif model_loaded:
                        status_text = "robot.model 확인 결과 Jack 미지원"
                        button_text = "Jack 미지원"
                    elif model_error:
                        status_text = f"robot.model 조회 재시도 중: {model_error}"
                        button_text = "Jack 비활성화"
                    else:
                        status_text = "Jack 지원 여부 확인 중 · robot.model(API 1500) 조회 중"
                        button_text = "확인 중"
                    return (
                        '<article class="action-card seer-jack-vehicle-action is-disabled">'
                        '<span class="ac-info"><strong>SEER - Jack</strong>'
                        f'<span>{status_text}{model_html}</span></span>'
                        f'<button class="btn" type="button" disabled>{button_text}</button></article>'
                    )
                jack_state = read_jack_status(view.get("jack_status_path"))
                io_path = _SEER_IO_VIEWS.get(spec_key)
                io_snapshot = SeerIOCache.read(io_path) if io_path is not None else None
                di2 = None
                if isinstance(io_snapshot, dict):
                    for channel in io_snapshot.get("DI", []):
                        if not isinstance(channel, dict):
                            continue
                        try:
                            channel_id = int(channel.get("id", -1))
                        except (TypeError, ValueError):
                            continue
                        if channel_id == 2 and bool(channel.get("valid", True)):
                            di2 = bool(channel.get("status", False))
                            break

                phase = str((jack_state or {}).get("phase", "unknown") or "unknown").lower()
                # DI2=ON is a physical lower-limit and therefore overrides any
                # stale session cache.  DI2=OFF alone cannot prove full UP.
                if di2 is True:
                    phase = "down"
                elif phase == "down" and di2 is False:
                    phase = "unknown"

                moving = phase in {"moving_up", "moving_down"}
                if phase == "up":
                    state_label = "Jack 상태: 올라감 · 상승 완료 신호 확인"
                    next_action = "seerJackUnload"
                    button = "Jack 내리기"
                    variant = ""
                elif phase == "down":
                    state_label = "Jack 상태: 내려감 · DI2 ON"
                    next_action = "seerJackLoad"
                    button = "Jack 올리기"
                    variant = " primary"
                elif phase == "moving_up":
                    state_label = "Jack 상태: 올라가는 중... · TASK 완료 대기"
                    next_action = "seerJackLoad"
                    button = "올라가는 중..."
                    variant = " primary"
                elif phase == "moving_down":
                    state_label = "Jack 상태: 내려가는 중... · TASK 완료 + DI2 대기"
                    next_action = "seerJackUnload"
                    button = "내려가는 중..."
                    variant = ""
                elif phase == "failed":
                    state_label = "Jack 상태: 마지막 동작 실패 · 위치 확인 필요"
                    next_action = "seerJackUnload"
                    button = "Jack 내리기"
                    variant = ""
                else:
                    state_label = (
                        "Jack 상태: 확인 필요 · DI2 OFF (완전 상승 여부는 TASK로 확인)"
                        if di2 is False
                        else "Jack 상태: 확인 중..."
                    )
                    # When the upper position is unknown, returning to the known
                    # DI2 lower-limit is the only position the current hardware
                    # can independently verify.
                    next_action = "seerJackUnload"
                    button = "Jack 내리기"
                    variant = ""

                anchor = render.action_anchor("seerJackLoad")
                disabled = " disabled" if moving else ""
                confirm = (
                    '<span class="muted">동작 완료 전에는 다음 Jack 명령을 보낼 수 없습니다.</span>'
                    if moving
                    else '<label class="confirm"><input type="checkbox" name="confirm" required> 실행 확인</label>'
                )
                message = str((jack_state or {}).get("message", "") or "").strip()
                support_text = capability_reason or "Jack 지원 확인"
                support_detail = (
                    f'<span class="muted">{render.esc(support_text)} · robot.model: {render.esc(model)}</span>'
                    if model else f'<span class="muted">{render.esc(support_text)}</span>'
                )
                message_detail = (
                    f'<span class="muted">{render.esc(message)}</span>' if message else ""
                )
                detail = support_detail + message_detail
                return (
                    f'<form id="{anchor}" class="action-card seer-jack-vehicle-action" '
                    f'method="post" action="/adapter/{render.esc(spec_key)}/action">'
                    f'{render._csrf_field(csrf)}'
                    f'{render._return_to_field(render._anchored(return_to, "seerJackLoad"))}'
                    f'<input type="hidden" name="action_type" value="{next_action}">'
                    '<span class="ac-info"><strong>SEER - Jack</strong>'
                    f'<span>{render.esc(state_label)}</span>{detail}</span>'
                    f'{confirm}'
                    f'<button class="btn{variant}" type="submit"{disabled}>{button}</button></form>'
                )
            if action_type not in _SEER_RECIPE_ACTION_TYPES.get(spec_key, set()):
                return original_card_action_form(
                    spec_key, action, csrf, return_to=return_to
                )
            # Recipe quick cards must not execute with missing/default values.
            # They are safe bookmarks into the full Actions form where the
            # operator reviews parameters and the motion confirmation.
            anchor = render.action_anchor(action_type)
            label = render.esc(getattr(action, "label", action_type))
            href = f"/adapter/{render.esc(spec_key)}/actions#{anchor}"
            return (
                '<article class="action-card seer-action-bookmark">'
                f'<span class="ac-info"><strong>{label}</strong>'
                '<span>Actions 입력·확인 화면으로 이동 · 즉시 실행하지 않음</span></span>'
                f'<a class="btn" href="{href}">{label}</a></article>'
            )

        def _seer_actions_robot_selector(spec) -> str:
            if getattr(spec, "manufacturer", "") != "seer":
                return ""
            current_key = str(getattr(spec, "key", "") or "")
            options = []
            for key, view in sorted(_SEER_MAP_VIEWS.items()):
                key = str(key or "")
                if not key:
                    continue
                view = view or {}
                label = str(view.get("label", "") or "").strip()
                ip = str(view.get("vehicle_ip", "") or "").strip()
                if not label:
                    label = ip or key
                elif ip and ip not in label:
                    label = f"{label} - {ip}"
                selected = ' selected' if key == current_key else ''
                options.append(
                    f'<option value="{render.esc(key)}"{selected}>{render.esc(label)}</option>'
                )
            if not options:
                return ""
            return (
                '<div class="section seer-actions-amr-selector">'
                '<form method="get" action="/actions" style="display:flex;gap:8px;align-items:end;flex-wrap:wrap;margin:0">'
                '<label style="min-width:280px">AMR 선택'
                '<select name="robot" aria-label="Actions AMR 선택">'
                + ''.join(options) +
                '</select></label>'
                '<button class="btn" type="submit">선택</button>'
                '</form></div>'
            )

        def actions_page(spec, *args, **kwargs):
            render_spec = (
                replace(spec, display_name=_seer_nickname_ip_label(spec))
                if getattr(spec, "manufacturer", "") == "seer" else spec
            )
            output = original_actions_page(render_spec, *args, **kwargs)
            selector = _seer_actions_robot_selector(spec)
            if selector:
                marker = '<main>'
                if marker in output:
                    output = output.replace(marker, marker + selector, 1)
                else:
                    output = selector + output
            return _decorate_seer_adapter_navigation(
                render, output, spec, current="actions"
            )

        def tests_page(spec, *args, **kwargs):
            render_spec = (
                replace(spec, display_name=_seer_nickname_ip_label(spec))
                if getattr(spec, "manufacturer", "") == "seer" else spec
            )
            output = original_tests_page(render_spec, *args, **kwargs)
            return _decorate_seer_adapter_navigation(
                render, output, spec, current="tests"
            )

        def logs_page(spec, *args, **kwargs):
            render_spec = (
                replace(spec, display_name=_seer_nickname_ip_label(spec))
                if getattr(spec, "manufacturer", "") == "seer" else spec
            )
            output = original_logs_page(render_spec, *args, **kwargs)
            return _decorate_seer_adapter_navigation(
                render, output, spec, current="logs"
            )

        def run_form(
            spec_key,
            action_type,
            label,
            motion,
            csrf,
            meta,
            parameters=(),
            acted=False,
            values=None,
        ):
            output = original_run_form(
                spec_key,
                action_type,
                label,
                motion,
                csrf,
                meta,
                parameters=parameters,
                acted=acted,
                values=values,
            )
            if not motion:
                return output
            confirmation = (
                '<label class="confirm"><input type="checkbox" '
                'name="confirm" required> 실제 이동 액션 실행 확인</label>'
            )
            return output.replace(
                '<button class="btn">실행</button>',
                confirmation + '<button class="btn primary">실행</button>',
                1,
            )

        def page(*args, **kwargs):
            output = original_page(*args, **kwargs)
            if "window.__seerPreserveFormsInstalled" in output:
                return output
            output = output.replace(
                "restart to apply",
                "SEER WebUI를 재시작하면 적용됩니다",
            )
            style = (
                '<style id="seer-static-flash">'
                '.ok,.error-notice{position:static!important;top:auto!important}'
                '.topbar>.seer-detail-heading{flex:0 0 100%;width:100%;'
                'justify-content:flex-start;order:3}'
                '@media (min-width:921px){'
                '.topnav{flex-wrap:nowrap;gap:2px}'
                '.topnav .nav-link{padding-left:8px;padding-right:8px}'
                '.head-actions{flex-wrap:nowrap}'
                '}'
                '.seer-vehicle-action-break{flex:0 0 100%;height:0;padding:0;margin:0}'
                '.seer-action-bookmark>.btn{width:100%;margin-top:auto;text-align:center}'
                '</style>'
            )
            script = f"<script>{_SEER_PRESERVE_FORM_INTERACTION_JS}</script>"
            selected_robot_script = (
                "<script id=\"seer-selected-robot-persistence\">"
                + _seer_selected_robot_persistence_script()
                + "</script>"
            )
            return output.replace(
                "</body>", style + script + selected_robot_script + _SQL_MANUAL_GUARD_JS + "</body>", 1
            )

        def poll_script(seconds):
            script = original_poll_script(seconds)
            script = script.replace(
                "if(a&&/^(INPUT|SELECT|TEXTAREA)$/.test(a.tagName))return;",
                "if(a&&/^(INPUT|SELECT|TEXTAREA)$/.test(a.tagName)"
                "&&!(a.closest&&a.closest('.poll-controls')))return;",
            )
            script = script.replace(
                "window.__amrPollTick=function(){var a=document.activeElement;",
                "window.__amrPollTick=function(){"
                "if(window.__seerEmergencyPending||window.__seerFormPending"
                "||window.__seerMapDragging"
                "||document.querySelector('.seer-map-dragging')"
                "||document.querySelector('.seer-map-nav-dialog.is-open'))return;"
                "var a=document.activeElement;",
            )
            script = script.replace(
                "if(f&&c)c.innerHTML=f.innerHTML;",
                "if(f&&c&&!window.__seerEmergencyPending&&!window.__seerFormPending"
                "&&!window.__seerMapDragging"
                "&&!document.querySelector('.seer-map-dragging')"
                "&&!document.querySelector('.seer-map-nav-dialog.is-open'))"
                "c.innerHTML=f.innerHTML;",
            )
            # The original WebUI gives this script its CSP nonce. Keep the map
            # interaction code in the same executable block: browsers do not
            # execute script tags in live-state HTML inserted via innerHTML.
            return script.replace(
                "</script>",
                SEER_MAP_INTERACTION_JS
                + "\n"
                + _SEER_EMERGENCY_INTERACTION_JS
                + "\n</script>",
                1,
            )

        def refresh_secs(q, default=5):
            # Original list/camera pages hard-code a 5-second default instead
            # of reading [web_ui]. Keep every SEER page at the same 1-second
            # display default while preserving an explicit ?refresh= value.
            selected_default = 1 if not q or "refresh" not in q else default
            return original_refresh_secs(q, selected_default)

        def instant_action_cards(snapshot):
            """Hide administrative FINISHED spam and keep one card per action type."""

            states = tuple(getattr(snapshot, "instant_action_states", None) or ())
            if not states:
                return ""
            hidden_types = {
                "cancelOrder",
                "clearErrors",
                "clearInstantActions",
                "seerCancelActiveAction",
                "seerResetActionErrors",
                "seerRefreshMap",
                "stateRequest",
                "factsheetRequest",
            }
            latest_by_type = {}
            order = []
            for state in states:
                if not isinstance(state, dict):
                    continue
                action_type = str(state.get("actionType", "") or "").strip()
                if not action_type or action_type in hidden_types:
                    continue
                if action_type not in latest_by_type:
                    order.append(action_type)
                latest_by_type[action_type] = state
            compact_states = [latest_by_type[action_type] for action_type in order]
            if not compact_states:
                return ""

            class SnapshotProxy:
                instant_action_states = compact_states

            return original_instant_action_cards(SnapshotProxy())

        def live_table(spec, snapshot):
            if getattr(spec, "manufacturer", "") != "seer" or snapshot is None:
                return original_live(spec, snapshot)
            if not getattr(snapshot, "connection_state", None):
                snapshot.connection_state = (
                    "ONLINE" if getattr(snapshot, "adapter_online", True) else "OFFLINE"
                )
            if getattr(snapshot, "paused", None) is None:
                snapshot.paused = (
                    str(getattr(snapshot, "working_state", "") or "").upper()
                    == "PAUSED"
                )
            blocked = bool(
                getattr(snapshot, "blocked", False)
                or getattr(snapshot, "field_violation", False)
                or str(getattr(snapshot, "working_state", "") or "").upper()
                == "BLOCKED"
            )
            output = original_live(spec, snapshot)
            if hasattr(snapshot, "acs_broker_connected"):
                connected = bool(snapshot.acs_broker_connected)
                old_acs = render._tele(
                    "ACS broker",
                    "connected" if connected else "disconnected",
                    "" if connected else "warn",
                )
                new_acs = render._tele(
                    "FMS MQTT",
                    "CONNECTED" if connected else "OFFLINE · local OK",
                    "good" if connected else "warn",
                )
                output = output.replace(old_acs, new_acs, 1)
            paused_card = render._tele("paused", snapshot.paused)
            output = output.replace(
                paused_card,
                render._tele(
                    "paused",
                    "PAUSED" if snapshot.paused else "RUNNING",
                    "warn" if snapshot.paused else "good",
                ),
                1,
            )
            blocked_card = render._tele(
                "blocked", "BLOCKED" if blocked else "CLEAR", "bad" if blocked else "good"
            )
            view = _SEER_MAP_VIEWS.get(getattr(spec, "key", ""))
            if view is None:
                grid_end = output.rfind("</div>")
                if grid_end >= 0:
                    return output[:grid_end] + blocked_card + output[grid_end:]
                return output + blocked_card
            marker = '<div class="map-card">'
            prefix = output[: output.rfind(marker)] if marker in output else output
            grid_end = prefix.rfind("</div>")
            if grid_end >= 0:
                prefix = prefix[:grid_end] + blocked_card + prefix[grid_end:]
            else:
                prefix += blocked_card
            return prefix + render_map_card(
                view["cache_path"],
                snapshot,
                position_unit=view["position_unit"],
                orientation_unit=view["orientation_unit"],
                adapter_key=spec.key,
                csrf_token=str(view.get("csrf", "")),
                return_to=f"/adapter/{spec.key}",
                active_route_path=view.get("active_route_path"),
                controller_status=read_controller_status_cache(
                    view.get("controller_status_path")
                ) if view.get("controller_status_path") is not None else None,
            )

        def emergency_forms(spec, csrf, return_to="", snapshot=None):
            if getattr(spec, "manufacturer", "") != "seer":
                return original_emergency(
                    spec, csrf, return_to=return_to, snapshot=snapshot
                )
            by_type = {
                getattr(action, "action_type", ""): action
                for action in spec.instant_actions
            }
            action = by_type.get("seerEmergencySwitch")
            parts = []
            if action is not None:
                raw = str(getattr(snapshot, "active_emergency_stop", "") or "NONE")
                active = raw.upper() not in ("", "NONE")
                accessibility_state = "활성 상태" if active else "비활성 상태"
                button_label = "비상정지 해제" if active else "비상정지"
                help_text = (
                    "현재 비상정지 상태입니다. 해제해도 이전 작업은 재개되지 않습니다."
                    if active
                    else "누르면 즉시 정지하고 진행 중인 작업을 취소합니다."
                )
                button_title = (
                    "누르면 비상정지를 즉시 해제합니다. 이전 작업은 재개되지 않습니다."
                    if active
                    else "누르면 비상정지를 즉시 활성화하고 진행 작업을 취소합니다."
                )
                button_style = (
                    "background:#13795b;color:#fff;border-color:#46d7a4;"
                    "box-shadow:0 0 0 2px rgba(70,215,164,.14)"
                    if active
                    else "background:#b4232f;color:#fff;border-color:#ff7b86;"
                    "box-shadow:0 0 0 2px rgba(255,91,105,.18)"
                )
                parts.append(
                    f'<form class="estop" data-seer-estop-form method="post" '
                    f'action="/adapter/{render.esc(spec.key)}/action">'
                    f'{render._csrf_field(csrf)}{render._return_to_field(return_to)}'
                    '<input type="hidden" name="action_type" value="seerEmergencySwitch">'
                    f'<small class="muted estop-help" style="display:block;margin-bottom:6px;'
                    f'max-width:100%;line-height:1.35;white-space:normal">{help_text}</small>'
                    f'<button class="btn estop" type="submit" aria-pressed="{str(active).lower()}" '
                    f'aria-label="비상정지 {accessibility_state}" '
                    f'style="{button_style}" title="{button_title}">{button_label}</button></form>'
                )
            motor = render._motor_control_card(
                spec, by_type, csrf, return_to=return_to, snapshot=snapshot
            )
            if motor:
                parts.append(motor)
            return "".join(parts)

        def jog_card(spec, *args, **kwargs):
            if getattr(spec, "manufacturer", "") != "seer":
                return original_jog(spec, *args, **kwargs)
            snapshot = kwargs.get("snapshot")
            csrf = str(kwargs.get("csrf", ""))
            limits = ManualDriveLimits.from_env()
            key = render.esc(spec.key)
            point_names = []
            charge_point_names = []
            view = _SEER_MAP_VIEWS.get(getattr(spec, "key", ""))
            model = read_map_cache(view["cache_path"]) if view is not None else None
            if isinstance(model, dict):
                point_names = sorted(
                    {
                        str(item.get("name", "")).strip()
                        for item in model.get("advanced_points", [])
                        if isinstance(item, dict) and str(item.get("name", "")).strip()
                    }
                )
                charge_point_names = sorted(
                    {
                        str(item.get("name", "")).strip()
                        for item in model.get("advanced_points", [])
                        if isinstance(item, dict)
                        and str(item.get("name", "")).strip()
                        and (
                            str(item.get("class", "")).strip().lower() == "chargepoint"
                            or "charge" in str(item.get("class", "")).strip().lower()
                            or str(item.get("name", "")).strip().upper().startswith("CP")
                        )
                    }
                )
            point_list_id = render.esc(f"seer-path-points-{spec.key}")
            point_options = "".join(
                f'<option value="{render.esc(name)}"></option>' for name in point_names
            )
            # Blank source emits a one-node VDA5050 target order. A named source
            # emits a two-node source->target order. Both use the selected
            # WebUI VDA5050 transport (FMS MQTT by default, Local fallback on demand).
            source_default = ""
            motor_state = (
                render._motor_label(snapshot) if snapshot is not None else "모터 상태 미상"
            )
            pad = (
                '<div class="jog-pad">'
                '<button type="button" class="btn jog-btn jog-up" data-dir="up" title="전진" disabled>&#9650;</button>'
                '<button type="button" class="btn jog-btn jog-left" data-dir="left" title="좌회전" disabled>&#9668;</button>'
                '<button type="button" class="btn danger jog-stop" title="정지">STOP</button>'
                '<button type="button" class="btn jog-btn jog-right" data-dir="right" title="우회전" disabled>&#9658;</button>'
                '<button type="button" class="btn jog-btn jog-down" data-dir="down" title="후진" disabled>&#9660;</button>'
                '</div>'
            )
            path_form_id = f"seer-path-nav-{str(getattr(spec, 'key', 'seer')).replace(':', '-').replace('.', '-')}"
            cp_json = json.dumps(charge_point_names, ensure_ascii=False).replace("<", "\u003c")
            robot_key_json = json.dumps(str(getattr(spec, "key", "seer")), ensure_ascii=False).replace("<", "\u003c")
            form_id_json = json.dumps(path_form_id)
            path_nav = (
                f'<form id="{render.esc(path_form_id)}" class="action-card seer-path-nav-form" method="post" action="/adapter/{key}/action">'
                f'{render._csrf_field(csrf)}{render._return_to_field(str(kwargs.get("return_to", "")))}'
                '<input type="hidden" name="action_type" value="vdaOrderRoute">'
                '<h3>Path Nav · VDA5050 /order</h3>'
                '<p class="muted">실물 SEER와 Simulator 모두 같은 VDA5050 order의 nodes[]/edges[]로 이동합니다. '
                'Source를 비우면 목표 node 하나의 order를 발행하고, Source를 지정하면 source→target 두 node order를 발행합니다. '
                'ChargePoint(CP)의 추가 전진은 Auto Charge 설정의 "일반 Path Nav" 체크와 공통 거리/속도를 자동 사용합니다.</p>'
                f'<datalist id="{point_list_id}">{point_options}</datalist>'
                '<div class="command-fields">'
                '<label class="mini-field">Target point '
                f'<input name="id" list="{point_list_id}" required maxlength="128" '
                'placeholder="LM1" autocomplete="off"></label>'
                '<label class="mini-field">Source point (optional) '
                f'<input name="source_id" list="{point_list_id}" maxlength="128" '
                f'value="{render.esc(source_default)}" placeholder="비우면 현재 위치 자동" autocomplete="off"></label>'
                '<label class="mini-field">Order ID (optional) '
                '<input name="order_id" maxlength="128" placeholder="비우면 WebUI가 자동 생성"></label></div>'
                '<label class="confirm"><input type="checkbox" name="confirm" required> '
                'VDA5050 order 전송 및 실제 이동 실행 확인</label>'
                '<button class="btn primary">Send VDA5050 Order</button></form>'
            )
            return (
                '<div class="cmd-wrap"><div class="manual jog-card action-card" '
                f'data-key="{key}" data-seer="1" data-trans="{limits.default_linear_mps}" '
                f'data-rot="{limits.default_angular_deg_s}" data-speed="{limits.default_linear_mps}">'
                f'<input type="hidden" id="mc-csrf" value="{render.esc(csrf)}">'
                '<div class="jog-head"><strong>키보드 / 버튼 수동조작</strong>'
                f'<span class="ac-state">현재: {render.esc(motor_state)}</span></div>'
                '<label class="confirm jog-arm-control" style="display:flex;align-items:center;gap:7px;margin:8px 0 10px">'
                '<input type="checkbox" name="manual_armed"> '
                '<strong>수동조작 활성화</strong> <span class="muted" data-jog-arm-state>수동조작 OFF</span></label>'
                f'{pad}'
                '<div class="command-fields">'
                '<label class="mini-field">전후진 속도 (m/s) '
                f'<input type="number" name="linear_speed" value="{limits.default_linear_mps}" '
                f'min="0.01" max="{limits.max_linear_mps}" step="0.01"></label>'
                '<label class="mini-field">회전 속도 (deg/s) '
                f'<input type="number" name="angular_speed_deg" value="{limits.default_angular_deg_s}" '
                f'min="1" max="{limits.max_angular_deg_s}" step="1"></label></div>'
                '<p class="muted">수동조작 활성화를 직접 체크해야 방향키/버튼 조작이 가능합니다. '
                '체크 후 30초 동안 방향키·버튼·속도 입력이 없으면 자동 OFF됩니다. 다른 브라우저 창이나 탭으로 포커스를 옮겨도 주행 중인 명령을 임의로 끊지 않으며, 실제 페이지를 닫거나 이동할 때만 안전정지합니다. 같은 화면의 카드 자동 갱신 중에는 유지됩니다. '
                '방향키를 누르는 동안 명령을 유지하고 키를 떼면 즉시 정지하며, 전진/후진과 좌/우 회전을 동시에 누를 수 있습니다.</p>'
                '<p class="muted">속도 입력칸은 숫자를 전부 지운 뒤 새 값을 입력할 수 있습니다. '
                '빈 값 편집 중에는 수동주행 명령을 보내지 않으며, 입력한 값은 화면을 이동해도 유지됩니다.</p>'
                f'<p class="muted">WebUI 안전 범위: 선속도 0.01–{limits.max_linear_mps:g} m/s, '
                f'각속도 1–{limits.max_angular_deg_s:g} deg/s. 장비 모델 제한을 넘지 않도록 '
                f'환경변수로 더 낮출 수 있습니다.</p></div>{path_nav}</div>'
            )

        render._mqtt_live_table = live_table
        render._instant_action_cards = instant_action_cards
        render._jog_card = jog_card
        render._emergency_forms = emergency_forms
        render._poll_script = poll_script
        render._refresh_secs = refresh_secs
        render._run_form = run_form
        render._card_action_form = card_action_form
        render.adapter_list_page = adapter_list_page
        render._nav = nav
        render.page = page
        render.adapter_detail_page = adapter_detail_page
        render.actions_page = actions_page
        render.tests_page = tests_page
        render.logs_page = logs_page
        server.WebUi._dispatch_get = dispatch_get
        server.WebUi._dispatch_post = dispatch_post
        render._JOG_JS = _SEER_AWARE_JOG_JS
        if "seerEmergencySwitch" not in render._EMERGENCY_ACTION_TYPES:
            render._EMERGENCY_ACTION_TYPES = (
                *render._EMERGENCY_ACTION_TYPES,
                "seerEmergencySwitch",
            )
        if "seerPathNav" not in render._DRIVE_ACTION_TYPES:
            render._DRIVE_ACTION_TYPES = (*render._DRIVE_ACTION_TYPES, "seerPathNav")
        if "seerSetDO" not in render._DRIVE_ACTION_TYPES:
            # The full API 1013/6001 interface lives on /io; keep the raw
            # instant action out of the generic Vehicle actions list.
            render._DRIVE_ACTION_TYPES = (*render._DRIVE_ACTION_TYPES, "seerSetDO")
        if 'seerMotorFaultRecover' not in render._DRIVE_ACTION_TYPES:
            render._DRIVE_ACTION_TYPES = (*render._DRIVE_ACTION_TYPES, 'seerMotorFaultRecover')
        # An emergency switch must remain one-click. Remove a stale entry as
        # well, so reloading this drop-in in a long-running test process cannot
        # retain the previous confirmation gate.
        server._CONFIRM_REQUIRED_ACTIONS = tuple(
            action_type
            for action_type in server._CONFIRM_REQUIRED_ACTIONS
            if action_type != "seerEmergencySwitch"
        )
        required_motion = (
            "seerPathNav",
            "seerCoordinateNav",
            "seerTranslate",
            "seerMoveStraightMM",
            "seerTurn",
            "seerJackLoad",
            "seerJackUnload",
        )
        server._CONFIRM_REQUIRED_ACTIONS = tuple(
            dict.fromkeys((*server._CONFIRM_REQUIRED_ACTIONS, *required_motion))
        )
        render._seer_dropin_operator_ui_installed = True

    @staticmethod
    def _register_map_view(spec, config, cache_path: Path) -> None:
        _SEER_MAP_VIEWS[spec.key] = {
            "label": _seer_nickname_ip_label(spec),
            "vehicle_ip": str(getattr(spec, "vehicle_host", "") or ""),
            "cache_path": Path(cache_path),
            "active_route_path": Path(cache_path).with_name("seer-active-route.json"),
            "block_runtime_path": Path(cache_path).with_name("seer-block-runtime.json"),
            "controller_status_path": Path(cache_path).with_name("seer-controller-status.json"),
            "jack_status_path": Path(cache_path).with_name("seer-jack-status.json"),
            "position_unit": str(config.factsheet.coordinate_unit_position),
            "orientation_unit": str(config.factsheet.coordinate_unit_orientation),
        }

    @staticmethod
    def _register_io_view(spec, cache_path: Path) -> None:
        _SEER_IO_VIEWS[spec.key] = Path(cache_path)

    def build_webui(self):
        from config.config import get_config  # pyright: ignore[reportMissingImports]
        from core import configio, ipc_paths  # pyright: ignore[reportMissingImports]
        from web.credentials import WebUiCredentials  # pyright: ignore[reportMissingImports]
        from web.server import WebUi  # pyright: ignore[reportMissingImports]

        self._patch_seer_title()
        self._patch_seer_operator_ui()
        ipc_paths.RUNTIME_ROOT = self.paths.ipc_root
        config = get_config(
            config_path=self.paths.config_path,
            extensions_path=self.paths.extensions_path,
            recipes_path=self.paths.recipes_path,
        )
        config.vehicle.manufacturer = "seer"
        config.vehicle.serial_number = self.serial
        config.vehicle.vehicle_ip = self.vehicle_ip or "127.0.0.1"
        config.vehicle.vehicle_port = self.state_port
        config.factsheet.series_name = "SEER"
        config.web_ui.enabled = True
        config.web_ui.host = self.host
        config.web_ui.port = self.requested_port

        spec = self._spec(config)
        _require_motion_confirmation((spec,))
        self._register_map_view(
            spec, config, self.paths.runtime_dir / "seer-map.json"
        )
        self._register_io_view(
            spec, self.paths.runtime_dir / "seer-io.json"
        )
        monitor = _seer_file_monitor(self.serial)
        trace = _build_vda_trace(config, self.paths.runtime_dir)
        self.vda_traces = {spec.key: trace}
        from .dropin_control import TcpControlSender

        sender = Vda5050WebSender(
            trace,
            TcpControlSender(self.control_host, self.control_ipc_port),
            mode=self.webui_vda_transport,
        )
        self.web = WebUi(
            specs=[spec],
            controllers={spec.key: self.controller},
            monitors={spec.key: monitor},
            senders={spec.key: sender},
            credentials=WebUiCredentials(self.username, self.password),
            host=self.host,
            port=self.requested_port,
            py=sys.executable,
            config_path=self.paths.config_path,
            validate_config=lambda: configio.validate_on_disk(self.paths.config_path),
            video_url="",
            camera_controller=None,
            camera_config=config.video,
            host_controller=None,
            urobot_controller=None,
            web_cfg=config.web_ui,
            robots_path=self.paths.robots_path,
            startup_error="",
        )
        _suppress_client_disconnect_tracebacks(self.web)
        self.web._seer_vda_traces = self.vda_traces
        self.web._seer_vda_senders = {spec.key: sender}
        self.web._seer_member_bindings = {
            spec.key: {
                "serial": self.serial,
                "vehicle_ip": self.vehicle_ip,
                "control_ipc_port": self.control_ipc_port,
                "runtime_dir": str(self.paths.runtime_dir),
                "map_cache_path": str(self.paths.runtime_dir / "seer-map.json"),
                "auto_charge_enabled": self.auto_charge_enabled,
                "charger_auto_restore_enabled": self.charger_auto_restore_enabled,
                "charger_ip": self.charger_ip,
                "auto_charge_mode": self.auto_charge_mode,
                "dock_charge_landmark": self.dock_charge_landmark,
                "dock_charge_mode": self.dock_charge_mode,
                "post_charge_push_distance_mm": self.post_charge_push_distance_mm,
                "post_charge_target_dz_mm": self.post_charge_target_dz_mm,
                "post_charge_push_speed_mps": self.post_charge_push_speed_mps,
                "charge_cp": self.charge_cp,
                "low_soc": self.low_soc,
                "high_soc": self.high_soc,
                "charge_do": self.charge_do,
                "docked_signal_do": self.docked_signal_do,
                "poll_interval_sec": self.poll_interval_sec,
                "dock_confirm_count": self.dock_confirm_count,
                "reconnect_delay_sec": self.reconnect_delay_sec,
                "terminal_status_timeout_sec": self.terminal_status_timeout_sec,
                "dock_position_tolerance_mm": self.dock_position_tolerance_mm,
                "dock_angle_tolerance_deg": self.dock_angle_tolerance_deg,
                "dock_release_position_tolerance_mm": self.dock_release_position_tolerance_mm,
                "dock_release_angle_tolerance_deg": self.dock_release_angle_tolerance_deg,
                "post_push_enabled": self.post_push_enabled,
                "post_push_sql_enabled": self.post_push_sql_enabled,
                "post_push_path_nav_enabled": self.post_push_path_nav_enabled,
                "post_push_distance_mm": self.post_push_distance_mm,
                "post_push_speed_mps": self.post_push_speed_mps,
            }
        }
        self.web._seer_sql_bridge = SqlBridge(
            config_path=self.paths.runtime_dir / "seer-sql-bridge.json",
            state_provider=lambda robot_key: _sql_bridge_state(self.web, robot_key),
            command_sender=lambda robot_key, target: _sql_bridge_send_target(self.web, robot_key, target),
            departure_sender=lambda robot_key: _sql_bridge_prepare_departure(self.web, robot_key),
            cancel_sender=lambda robot_key: _sql_bridge_cancel_order(self.web, robot_key),
            release_sender=lambda robot_key: _sql_bridge_release_external_move(self.web, robot_key),
            dock_sender=lambda robot_key: _sql_bridge_send_dock(self.web, robot_key),
            dock_cancel_sender=lambda robot_key: _sql_bridge_cancel_dock(self.web, robot_key),
        )
        _seed_sql_bridge_from_launch_config(
            self.web._seer_sql_bridge, self.launch_config_path, spec.key, (spec.key,)
        )
        self.web._seer_sql_tables = ()
        self.web._seer_sql_table_preview = {}
        self.web._seer_launch_config_path = self.launch_config_path
        self.web._seer_mqtt_host = str(self.mqtt_host or config.mqtt_broker.host)
        self.web._seer_mqtt_port = int(self.mqtt_port or config.mqtt_broker.port)

        def apply_mqtt_endpoint(host: str, port: int) -> Tuple[bool, str]:
            try:
                host = str(host or "").strip()
                port = int(port)
                if not host:
                    raise ValueError("MQTT Host를 입력하세요")
                if not 1 <= port <= 65535:
                    raise ValueError("MQTT Port는 1~65535 범위여야 합니다")
                save_launch_config(
                    self.launch_config_path,
                    mqtt_host=host,
                    mqtt_port=port,
                )
                was_running = self.controller.poll().active_state == "active"
                self.mqtt_host = host
                self.mqtt_port = port
                _write_runtime_mqtt_config(self.paths.config_path, host, port)
                current_spec = self.web._specs.get(spec.key)
                if current_spec is not None:
                    self.web._specs[spec.key] = replace(
                        current_spec, mqtt_host=host, mqtt_port=port
                    )
                self.web._seer_mqtt_host = host
                self.web._seer_mqtt_port = port
                if was_running:
                    _preserve_live_soc_for_restart(self.web, spec.key, self)
                    ok, message = self.controller.restart()
                    if not ok:
                        return False, f"설정 저장 완료, Adapter 재시작 실패: {message}"
                state = "ONLINE" if _mqtt_endpoint_online(host, port) else "OFFLINE"
                return True, f"MQTT {host}:{port} 저장·적용 완료 · 현재 {state}"
            except Exception as exc:  # noqa: BLE001 - operator-facing apply result
                return False, f"{type(exc).__name__}: {exc}"

        self.web._seer_mqtt_applier = apply_mqtt_endpoint
        _bind_seer_hcl_sources(self.web, self.paths)

        def validate_recipe(candidate: Path) -> Tuple[bool, str]:
            try:
                get_config(
                    config_path=self.paths.config_path,
                    extensions_path=self.paths.extensions_path,
                    recipes_path=candidate,
                )
                return True, "SEER Recipe valid"
            except Exception as exc:  # noqa: BLE001 - operator-facing validation
                return False, f"{type(exc).__name__}: {exc}"

        def apply_recipe() -> Tuple[bool, str]:
            try:
                next_config = get_config(
                    config_path=self.paths.config_path,
                    extensions_path=self.paths.extensions_path,
                    recipes_path=self.paths.recipes_path,
                )
                next_config.vehicle.manufacturer = "seer"
                next_config.vehicle.serial_number = self.serial
                next_config.vehicle.vehicle_ip = self.vehicle_ip or "127.0.0.1"
                next_config.vehicle.vehicle_port = self.state_port
                next_config.factsheet.series_name = "SEER"
                next_spec = self._spec(next_config)
                self.web._specs[next_spec.key] = next_spec
                _require_motion_confirmation((next_spec,))
                _preserve_live_soc_for_restart(self.web, spec.key, self)
                ok, message = self.controller.restart()
                return bool(ok), message
            except Exception as exc:  # noqa: BLE001 - operator-facing apply result
                return False, f"{type(exc).__name__}: {exc}"

        _bind_seer_recipe_builder(
            self.web,
            validate_recipe=validate_recipe,
            apply_recipe=apply_recipe,
        )
        self.web._seer_recipe_paths = {spec.key: self.paths.recipes_path}
        self.web._seer_recipe_validators = {spec.key: validate_recipe}
        self.web._seer_recipe_appliers = {spec.key: apply_recipe}

        def apply_auto_charge(settings: Mapping[str, object]) -> Tuple[bool, str]:
            try:
                normalized = _normalize_auto_charge_settings(settings)
                robot_cfg = SeerRobotConfig(
                    serial=self.serial,
                    vehicle_ip=self.vehicle_ip,
                    simulator=self.simulator,
                    x=self.x,
                    y=self.y,
                    theta=self.theta,
                    battery=self.battery,
                    charging=self.charging,
                    state_port=self.state_port,
                    control_port=self.control_port,
                    task_port=self.task_port,
                    config_port=self.config_port,
                    other_port=self.other_port,
                    motor_names=self.motor_names,
                    mqtt_host=self.mqtt_host,
                    mqtt_port=self.mqtt_port,
                    auto_start=self.auto_start,
                    **normalized,
                )
                merge_save_seer_fleet(self.paths.robots_path, (robot_cfg,))
                was_running = self.controller.poll().active_state == "active"
                _apply_auto_charge_attributes(self, normalized)
                _refresh_auto_charge_binding(self.web, spec.key, self)
                if was_running:
                    _preserve_live_soc_for_restart(self.web, spec.key, self)
                    ok, message = self.controller.restart()
                    if not ok:
                        return False, f"설정 저장 완료, Adapter 재시작 실패: {message}"
                    return True, f"{self.serial} 자동충전 설정 저장 및 Adapter 재시작 완료"
                return True, f"{self.serial} 자동충전 설정 저장 완료 (Adapter는 정지 상태)"
            except Exception as exc:  # noqa: BLE001 - operator-facing apply result
                return False, f"{type(exc).__name__}: {exc}"

        self.web._seer_auto_charge_appliers = {spec.key: apply_auto_charge}
        _SEER_MAP_VIEWS[spec.key]["csrf"] = self.web._csrf
        return self.web

    @property
    def port(self) -> int:
        if self.web is None:
            return self.requested_port
        return self.web.port

    @staticmethod
    def _install_shutdown_handlers(stop_requested: threading.Event):
        """Translate Ctrl+C/SIGTERM into one graceful shutdown request.

        Windows may defer ``KeyboardInterrupt`` while the main thread is in an
        unbounded ``Thread.join``.  A short event wait below gives Python a
        regular chance to run these signal handlers.  Signal registration is
        skipped when ``serve`` is called outside the main thread (mainly tests).
        """

        previous = {}
        if threading.current_thread() is not threading.main_thread():
            return lambda: None

        def request_stop(signum, _frame) -> None:
            if not stop_requested.is_set():
                print(f"\nStopping SEER WebUI (signal {signum}) ...", flush=True)
            from .watchdog_bridge import mark_operator_stop
            mark_operator_stop()
            stop_requested.set()

        # SIGBREAK is included for Windows terminals and for automated
        # process-group shutdown checks.  A normal Ctrl+C arrives as SIGINT.
        for name in ("SIGINT", "SIGTERM", "SIGBREAK"):
            signum = getattr(signal, name, None)
            if signum is None:
                continue
            previous[signum] = signal.getsignal(signum)
            signal.signal(signum, request_stop)

        def restore() -> None:
            for signum, handler in previous.items():
                signal.signal(signum, handler)

        return restore

    @staticmethod
    def _wait_for_stop(web, stop_requested: threading.Event) -> None:
        """Wait responsively instead of calling the original unbounded join."""

        server_thread = getattr(web, "_thread", None)
        if server_thread is None:
            return
        from .adapter_recovery import run as run_adapter_recovery
        from .charge_log_health import watch as watch_charge_log
        recovery_thread = threading.Thread(target=run_adapter_recovery,args=(web,stop_requested),
                                           name="seer-adapter-recovery",daemon=True)
        log_thread = threading.Thread(target=watch_charge_log, args=(web, stop_requested),
                                      name="seer-charge-log-watch", daemon=True)
        recovery_thread.start()
        log_thread.start()
        try:
            from .watchdog_bridge import heartbeat, recovery_requested, preserve_requests, install_health_probe
            install_health_probe(web)
            next_heartbeat = 0.
            while server_thread.is_alive() and not stop_requested.wait(0.2):
                now = time.monotonic()
                if now >= next_heartbeat:
                    next_heartbeat = now + 2.
                    heartbeat(web)
                    if recovery_requested(web):
                        preserve_requests(web)
                        break
            if not stop_requested.is_set():
                preserve_requests(web)
        finally:
            stop_requested.set()
            recovery_thread.join(timeout=12.)
            log_thread.join(timeout=2.)

    def serve(self) -> int:
        web = self.build_webui()
        _enable_browser_presence(web)
        stop_requested = threading.Event()
        restore_handlers = self._install_shutdown_handlers(stop_requested)
        web_started = False
        try:
            for trace in self.vda_traces.values():
                trace.start()
            sql_bridge = getattr(web, "_seer_sql_bridge", None)
            if sql_bridge is not None:
                sql_bridge.start()
            from .watchdog_bridge import startup_requested, publish_process
            if startup_requested(self.controller, self.auto_start):
                ok, message = self.controller.start()
                print(message)
                if not ok:
                    print("WebUI will remain available so the adapter can be started again.")
            else:
                publish_process(self.controller, 'stopped')
            if not stop_requested.is_set():
                web.start()
                web_started = True
                _open_or_reuse_browser(web, self.host)
                print(f"SEER WebUI: http://{self.host}:{web.port}/")
                print(f"Runtime config: {self.paths.config_path}")
                print(f"Adapter log: {self.paths.log_path}")
                print("Press Ctrl+C once to stop WebUI and Adapter.")
                self._wait_for_stop(web, stop_requested)
        except KeyboardInterrupt:
            # Fallback for an interpreter/platform that did not accept the
            # explicit signal handler above.
            print("\nStopping SEER WebUI ...", flush=True)
            from .watchdog_bridge import mark_operator_stop
            mark_operator_stop()
            stop_requested.set()
        finally:
            from .watchdog_bridge import preserve_requests
            preserve_requests(web)
            sql_bridge = getattr(web, "_seer_sql_bridge", None)
            if sql_bridge is not None:
                sql_bridge.stop()
            try:
                if web_started:
                    web.stop()
            finally:
                try:
                    from .watchdog_bridge import shutdown_controller
                    _ok, message = shutdown_controller(self.controller,web)
                    print(message)
                finally:
                    try:
                        for trace in self.vda_traces.values():
                            trace.stop()
                    finally:
                        restore_handlers()
        print("SEER WebUI stopped.")
        return 0


def _write_fleet_manifest(members: Sequence[SeerWebUiApplication]) -> Path:
    """Persist active members while retaining settings for inactive known AMRs."""

    if not members:
        raise ValueError("at least one SEER member is required")
    path = members[0].paths.robots_path
    robots = tuple(
        SeerRobotConfig(
            serial=member.serial,
            vehicle_ip=member.vehicle_ip,
            simulator=member.simulator,
            x=member.x,
            y=member.y,
            theta=member.theta,
            battery=member.battery,
            charging=member.charging,
            state_port=member.state_port,
            control_port=member.control_port,
            task_port=member.task_port,
            config_port=member.config_port,
            other_port=member.other_port,
            motor_names=member.motor_names,
            mqtt_host=member.mqtt_host,
            mqtt_port=member.mqtt_port,
            auto_start=member.auto_start,
            auto_charge_enabled=member.auto_charge_enabled,
            charger_auto_restore_enabled=member.charger_auto_restore_enabled,
            charger_ip=member.charger_ip,
            auto_charge_mode=member.auto_charge_mode,
            dock_charge_landmark=member.dock_charge_landmark,
            dock_charge_mode=member.dock_charge_mode,
            post_charge_push_distance_mm=member.post_charge_push_distance_mm,
            post_charge_target_dz_mm=member.post_charge_target_dz_mm,
            post_charge_push_speed_mps=member.post_charge_push_speed_mps,
            charge_cp=member.charge_cp,
            low_soc=member.low_soc,
            high_soc=member.high_soc,
            charge_do=member.charge_do,
            docked_signal_do=member.docked_signal_do,
            poll_interval_sec=member.poll_interval_sec,
            dock_confirm_count=member.dock_confirm_count,
            reconnect_delay_sec=member.reconnect_delay_sec,
            terminal_status_timeout_sec=member.terminal_status_timeout_sec,
            dock_position_tolerance_mm=member.dock_position_tolerance_mm,
            dock_angle_tolerance_deg=member.dock_angle_tolerance_deg,
            dock_release_position_tolerance_mm=member.dock_release_position_tolerance_mm,
            dock_release_angle_tolerance_deg=member.dock_release_angle_tolerance_deg,
            post_push_enabled=member.post_push_enabled,
            post_push_sql_enabled=member.post_push_sql_enabled,
            post_push_path_nav_enabled=member.post_push_path_nav_enabled,
            post_push_distance_mm=member.post_push_distance_mm,
            post_push_speed_mps=member.post_push_speed_mps,
        )
        for member in members
    )
    merge_save_seer_fleet(path, robots)
    return path


class SeerFleetWebUiApplication:
    """One unchanged repository WebUI managing multiple SEER AMRs."""

    def __init__(
        self,
        *,
        robots: Sequence[SeerRobotConfig],
        username: str,
        password: str,
        host: str = "127.0.0.1",
        port: int = 9010,
        mqtt_host: Optional[str] = None,
        mqtt_port: Optional[int] = None,
        auto_start: bool = True,
        webui_vda_transport: str = "mqtt",
        runtime_root: Optional[Path] = None,
        ipc_root: Optional[Path] = None,
        fleet_path: Optional[Path] = None,
        launch_config_path: Optional[Path] = None,
    ) -> None:
        self.robots = tuple(
            robot.with_global_mqtt(mqtt_host, mqtt_port)
            for robot in validate_seer_fleet(robots)
        )
        self.username = username.strip()
        self.password = password
        self.host = str(host)
        self.requested_port = int(port)
        self.launch_config_path = Path(launch_config_path).resolve() if launch_config_path is not None else DEFAULT_LAUNCH_CONFIG_PATH.resolve()
        self.webui_vda_transport = str(webui_vda_transport or "mqtt").strip().lower()
        if self.webui_vda_transport not in {"local", "mqtt"}:
            raise ValueError("webui_vda_transport must be 'local' or 'mqtt'")
        self.runtime_root = (
            Path(runtime_root)
            if runtime_root is not None
            else SEER_CLIENT_ROOT / "runtime"
        )
        self.ipc_root = (
            Path(ipc_root)
            if ipc_root is not None
            else self.runtime_root / "ipc"
        )
        self.nickname_path = self.runtime_root / "amr-nicknames.json"
        self.nicknames = _load_amr_nicknames(self.nickname_path)
        from .dropin_control import reserve_local_ports

        self.members = []
        fleet_control_ports = reserve_local_ports(len(self.robots))
        for robot, control_ipc_port in zip(self.robots, fleet_control_ports):
            paths = DropInPaths.for_robot(
                robot.serial,
                runtime_root=self.runtime_root,
                ipc_root=self.ipc_root,
            )
            self.members.append(
                SeerWebUiApplication(
                    serial=robot.serial,
                    simulator=robot.simulator,
                    vehicle_ip=robot.vehicle_ip,
                    username=self.username,
                    password=self.password,
                    host=self.host,
                    port=self.requested_port,
                    mqtt_host=robot.mqtt_host,
                    mqtt_port=robot.mqtt_port,
                    x=robot.x,
                    y=robot.y,
                    theta=robot.theta,
                    battery=robot.battery,
                    charging=robot.charging,
                    state_port=robot.state_port,
                    control_port=robot.control_port,
                    task_port=robot.task_port,
                    config_port=robot.config_port,
                    other_port=robot.other_port,
                    motor_names=robot.motor_names,
                    auto_start=bool(auto_start and robot.auto_start),
                    auto_charge_enabled=robot.auto_charge_enabled,
                    charger_auto_restore_enabled=robot.charger_auto_restore_enabled,
                    charger_ip=robot.charger_ip,
                    auto_charge_mode=robot.auto_charge_mode,
                    dock_charge_landmark=robot.dock_charge_landmark,
                    dock_charge_mode=robot.dock_charge_mode,
                    post_charge_push_distance_mm=robot.post_charge_push_distance_mm,
                    post_charge_target_dz_mm=robot.post_charge_target_dz_mm,
                    post_charge_push_speed_mps=robot.post_charge_push_speed_mps,
                    charge_cp=robot.charge_cp,
                    low_soc=robot.low_soc,
                    high_soc=robot.high_soc,
                    charge_do=robot.charge_do,
                    docked_signal_do=robot.docked_signal_do,
                    poll_interval_sec=robot.poll_interval_sec,
                    dock_confirm_count=robot.dock_confirm_count,
                    reconnect_delay_sec=robot.reconnect_delay_sec,
                    terminal_status_timeout_sec=robot.terminal_status_timeout_sec,
                    dock_position_tolerance_mm=robot.dock_position_tolerance_mm,
                    dock_angle_tolerance_deg=robot.dock_angle_tolerance_deg,
                    dock_release_position_tolerance_mm=robot.dock_release_position_tolerance_mm,
                    dock_release_angle_tolerance_deg=robot.dock_release_angle_tolerance_deg,
                    post_push_enabled=robot.post_push_enabled,
                    post_push_sql_enabled=robot.post_push_sql_enabled,
                    post_push_path_nav_enabled=robot.post_push_path_nav_enabled,
                    post_push_distance_mm=robot.post_push_distance_mm,
                    post_push_speed_mps=robot.post_push_speed_mps,
                    webui_vda_transport=self.webui_vda_transport,
                    paths=paths,
                    control_ipc_port=control_ipc_port,
                    launch_config_path=self.launch_config_path,
                )
            )
        for member in self.members:
            member.sql_dock_snapshot_path = self.runtime_root / "seer-sql-dock-live.json"
        self.robots_path = (
            Path(fleet_path).resolve()
            if fleet_path is not None
            else _write_fleet_manifest(self.members)
        )
        self.web = None
        self.specs = []
        self.controllers = {}
        self.monitors = {}
        self.senders = {}
        self.vda_traces = {}

    def _validate_configs(self):
        from config.config import get_config  # pyright: ignore[reportMissingImports]

        for member in self.members:
            try:
                get_config(
                    config_path=member.paths.config_path,
                    extensions_path=member.paths.extensions_path,
                    recipes_path=member.paths.recipes_path,
                )
            except Exception as exc:  # noqa: BLE001 - operator-facing validation
                return False, f"{member.serial}: {type(exc).__name__}: {exc}"
        return True, f"{len(self.members)} SEER configs valid"

    def _validate_robots(self):
        try:
            load_seer_fleet(self.robots_path)
            return True, "SEER fleet valid; restart WebUI to apply changes"
        except SeerFleetError as exc:
            return False, str(exc)

    def build_webui(self):
        from config.config import get_config  # pyright: ignore[reportMissingImports]
        from core import ipc_paths  # pyright: ignore[reportMissingImports]
        from web.credentials import WebUiCredentials  # pyright: ignore[reportMissingImports]
        from web.server import WebUi  # pyright: ignore[reportMissingImports]

        SeerWebUiApplication._patch_seer_title()
        SeerWebUiApplication._patch_seer_operator_ui()
        ipc_paths.RUNTIME_ROOT = self.ipc_root
        configs = []
        specs = []
        controllers = {}
        monitors = {}
        senders = {}
        traces = {}
        for robot, member in zip(self.robots, self.members):
            config = get_config(
                config_path=member.paths.config_path,
                extensions_path=member.paths.extensions_path,
                recipes_path=member.paths.recipes_path,
            )
            config.vehicle.manufacturer = "seer"
            config.vehicle.serial_number = member.serial
            config.vehicle.vehicle_ip = member.vehicle_ip or "127.0.0.1"
            config.vehicle.vehicle_port = member.state_port
            config.factsheet.series_name = "SEER"
            config.web_ui.enabled = True
            config.web_ui.host = self.host
            config.web_ui.port = self.requested_port
            display_name = (
                self.nicknames.get(member.vehicle_ip)
                or f"SEER {member.serial}"
            )
            spec = member._spec(
                config,
                key=robot.key,
                display_name=display_name,
            )
            member._register_map_view(
                spec, config, member.paths.runtime_dir / "seer-map.json"
            )
            member._register_io_view(
                spec, member.paths.runtime_dir / "seer-io.json"
            )
            configs.append(config)
            specs.append(spec)
            controllers[spec.key] = member.controller
            monitors[spec.key] = _seer_file_monitor(member.serial)
            trace = _build_vda_trace(config, member.paths.runtime_dir)
            traces[spec.key] = trace
            from .dropin_control import TcpControlSender

            senders[spec.key] = Vda5050WebSender(
                trace,
                TcpControlSender(member.control_host, member.control_ipc_port),
                mode=self.webui_vda_transport,
            )

        base_config = configs[0]
        self.specs = specs
        self.controllers = controllers
        self.monitors = monitors
        self.senders = senders
        self.vda_traces = traces
        _require_motion_confirmation(specs)
        self.web = WebUi(
            specs=specs,
            controllers=controllers,
            monitors=monitors,
            senders=senders,
            credentials=WebUiCredentials(self.username, self.password),
            host=self.host,
            port=self.requested_port,
            py=sys.executable,
            config_path=self.members[0].paths.config_path,
            validate_config=self._validate_configs,
            video_url="",
            camera_controller=None,
            camera_config=base_config.video,
            host_controller=None,
            urobot_controller=None,
            web_cfg=base_config.web_ui,
            robots_path=self.robots_path,
            validate_robots=self._validate_robots,
            startup_error="",
        )
        _suppress_client_disconnect_tracebacks(self.web)
        self.web._seer_vda_traces = self.vda_traces
        self.web._seer_vda_senders = self.senders
        self.web._seer_member_bindings = {
            spec.key: {
                "serial": member.serial,
                "vehicle_ip": member.vehicle_ip,
                "control_ipc_port": member.control_ipc_port,
                "runtime_dir": str(member.paths.runtime_dir),
                "map_cache_path": str(member.paths.runtime_dir / "seer-map.json"),
                "auto_charge_enabled": member.auto_charge_enabled,
                "charger_auto_restore_enabled": member.charger_auto_restore_enabled,
                "charger_ip": member.charger_ip,
                "auto_charge_mode": member.auto_charge_mode,
                "dock_charge_landmark": member.dock_charge_landmark,
                "dock_charge_mode": member.dock_charge_mode,
                "post_charge_push_distance_mm": member.post_charge_push_distance_mm,
                "post_charge_target_dz_mm": member.post_charge_target_dz_mm,
                "post_charge_push_speed_mps": member.post_charge_push_speed_mps,
                "charge_cp": member.charge_cp,
                "low_soc": member.low_soc,
                "high_soc": member.high_soc,
                "charge_do": member.charge_do,
                "docked_signal_do": member.docked_signal_do,
                "poll_interval_sec": member.poll_interval_sec,
                "dock_confirm_count": member.dock_confirm_count,
                "reconnect_delay_sec": member.reconnect_delay_sec,
                "terminal_status_timeout_sec": member.terminal_status_timeout_sec,
                "dock_position_tolerance_mm": member.dock_position_tolerance_mm,
                "dock_angle_tolerance_deg": member.dock_angle_tolerance_deg,
                "dock_release_position_tolerance_mm": member.dock_release_position_tolerance_mm,
                "dock_release_angle_tolerance_deg": member.dock_release_angle_tolerance_deg,
                "post_push_enabled": member.post_push_enabled,
                "post_push_sql_enabled": member.post_push_sql_enabled,
                "post_push_path_nav_enabled": member.post_push_path_nav_enabled,
                "post_push_distance_mm": member.post_push_distance_mm,
                "post_push_speed_mps": member.post_push_speed_mps,
            }
            for spec, member in zip(specs, self.members)
        }
        self.web._seer_sql_bridge = SqlBridge(
            config_path=self.runtime_root / "seer-sql-bridge.json",
            state_provider=lambda robot_key: _sql_bridge_state(self.web, robot_key),
            command_sender=lambda robot_key, target: _sql_bridge_send_target(self.web, robot_key, target),
            departure_sender=lambda robot_key: _sql_bridge_prepare_departure(self.web, robot_key),
            cancel_sender=lambda robot_key: _sql_bridge_cancel_order(self.web, robot_key),
            release_sender=lambda robot_key: _sql_bridge_release_external_move(self.web, robot_key),
            dock_sender=lambda robot_key: _sql_bridge_send_dock(self.web, robot_key),
            dock_cancel_sender=lambda robot_key: _sql_bridge_cancel_dock(self.web, robot_key),
        )
        _seed_sql_bridge_from_launch_config(
            self.web._seer_sql_bridge,
            self.launch_config_path,
            specs[0].key,
            tuple(spec.key for spec in specs),
        )
        self.web._seer_sql_tables = ()
        self.web._seer_sql_table_preview = {}
        self.web._seer_launch_config_path = self.launch_config_path
        first_mqtt_host = next((str(member.mqtt_host or "").strip() for member in self.members if str(member.mqtt_host or "").strip()), "127.0.0.1")
        first_mqtt_port = next((int(member.mqtt_port) for member in self.members if member.mqtt_port), 1883)
        self.web._seer_mqtt_host = first_mqtt_host
        self.web._seer_mqtt_port = first_mqtt_port

        def apply_fleet_mqtt_endpoint(host: str, port: int) -> Tuple[bool, str]:
            try:
                host = str(host or "").strip()
                port = int(port)
                if not host:
                    raise ValueError("MQTT Host를 입력하세요")
                if not 1 <= port <= 65535:
                    raise ValueError("MQTT Port는 1~65535 범위여야 합니다")
                save_launch_config(
                    self.launch_config_path,
                    mqtt_host=host,
                    mqtt_port=port,
                )
                updated_robots = tuple(
                    replace(robot, mqtt_host=host, mqtt_port=port)
                    for robot in self.robots
                )
                validated = validate_seer_fleet(updated_robots)
                merge_save_seer_fleet(self.robots_path, validated)
                restart_failures = []
                for robot, member in zip(validated, self.members):
                    was_running = member.controller.poll().active_state == "active"
                    member.mqtt_host = host
                    member.mqtt_port = port
                    _write_runtime_mqtt_config(member.paths.config_path, host, port)
                    current_spec = self.web._specs.get(robot.key)
                    if current_spec is not None:
                        self.web._specs[robot.key] = replace(
                            current_spec, mqtt_host=host, mqtt_port=port
                        )
                    if was_running:
                        _preserve_live_soc_for_restart(self.web, robot.key, member)
                        ok, message = member.controller.restart()
                        if not ok:
                            restart_failures.append(f"{member.serial}: {message}")
                self.robots = tuple(validated)
                self.web._seer_mqtt_host = host
                self.web._seer_mqtt_port = port
                if restart_failures:
                    return False, "설정 저장 완료, Adapter 재시작 실패: " + "; ".join(restart_failures)
                state = "ONLINE" if _mqtt_endpoint_online(host, port) else "OFFLINE"
                return True, f"MQTT {host}:{port} 전체 AMR 저장·적용 완료 · 현재 {state}"
            except Exception as exc:  # noqa: BLE001 - operator-facing apply result
                return False, f"{type(exc).__name__}: {exc}"

        self.web._seer_mqtt_applier = apply_fleet_mqtt_endpoint

        auto_charge_appliers = {}
        for index, (robot, member) in enumerate(zip(self.robots, self.members)):
            def apply_member_auto_charge(
                settings: Mapping[str, object],
                *,
                _index=index,
                _key=robot.key,
                _member=member,
            ) -> Tuple[bool, str]:
                try:
                    normalized = _normalize_auto_charge_settings(settings)
                    updated = list(self.robots)
                    updated[_index] = replace(updated[_index], **normalized)
                    validated = validate_seer_fleet(tuple(updated))
                    # Persist before changing the live command factory so a
                    # failed disk write cannot leave memory and disk diverged.
                    merge_save_seer_fleet(self.robots_path, validated)
                    was_running = _member.controller.poll().active_state == "active"
                    self.robots = tuple(validated)
                    _apply_auto_charge_attributes(_member, normalized)
                    _refresh_auto_charge_binding(self.web, _key, _member)
                    if was_running:
                        _preserve_live_soc_for_restart(self.web, _key, _member)
                        ok, message = _member.controller.restart()
                        if not ok:
                            return False, f"설정 저장 완료, {_member.serial} Adapter 재시작 실패: {message}"
                        return True, f"{_member.serial} 자동충전 설정 저장 및 Adapter 재시작 완료"
                    return True, f"{_member.serial} 자동충전 설정 저장 완료 (Adapter는 정지 상태)"
                except Exception as exc:  # noqa: BLE001 - operator-facing apply result
                    return False, f"{_member.serial}: {type(exc).__name__}: {exc}"

            auto_charge_appliers[robot.key] = apply_member_auto_charge
        self.web._seer_auto_charge_appliers = auto_charge_appliers
        self.web._seer_nickname_path = self.nickname_path
        self.web._seer_nicknames = dict(self.nicknames)
        _bind_seer_hcl_sources(self.web, self.members[0].paths)

        # Block Builder Recipes are isolated per AMR.  The selected robot key
        # chooses one recipes.hcl, one validator, one spec update, and one
        # Adapter restart.  Other AMRs continue running untouched.
        recipe_paths = {}
        recipe_validators = {}
        recipe_appliers = {}

        for robot, member in zip(self.robots, self.members):
            recipe_paths[robot.key] = member.paths.recipes_path

            def validate_member_recipe(candidate: Path, *, _member=member) -> Tuple[bool, str]:
                try:
                    get_config(
                        config_path=_member.paths.config_path,
                        extensions_path=_member.paths.extensions_path,
                        recipes_path=candidate,
                    )
                    return True, f"{_member.serial} Recipe valid"
                except Exception as exc:  # noqa: BLE001 - operator-facing validation
                    return False, f"{_member.serial}: {type(exc).__name__}: {exc}"

            def apply_member_recipe(*, _robot=robot, _member=member) -> Tuple[bool, str]:
                try:
                    next_config = get_config(
                        config_path=_member.paths.config_path,
                        extensions_path=_member.paths.extensions_path,
                        recipes_path=_member.paths.recipes_path,
                    )
                    next_config.vehicle.manufacturer = "seer"
                    next_config.vehicle.serial_number = _member.serial
                    next_config.vehicle.vehicle_ip = _member.vehicle_ip or "127.0.0.1"
                    next_config.vehicle.vehicle_port = _member.state_port
                    next_config.factsheet.series_name = "SEER"
                    current = self.web._specs.get(_robot.key)
                    display_name = (
                        getattr(current, "display_name", "")
                        or self.nicknames.get(_member.vehicle_ip)
                        or f"SEER {_member.serial}"
                    )
                    next_spec = _member._spec(
                        next_config,
                        key=_robot.key,
                        display_name=display_name,
                    )
                    self.web._specs[_robot.key] = next_spec
                    self.specs = [
                        next_spec if item.key == _robot.key else item
                        for item in self.specs
                    ]
                    _require_motion_confirmation((next_spec,))
                    _preserve_live_soc_for_restart(self.web, _robot.key, _member)
                    ok, message = _member.controller.restart()
                    if not ok:
                        return False, f"{_member.serial}: {message}"
                    if not _wait_tcp_ready(
                        _member.control_host, _member.control_ipc_port, timeout=10.0
                    ):
                        return False, (
                            f"{_member.serial}: Adapter는 재시작됐지만 Block Builder 제어 채널 "
                            f"{_member.control_host}:{_member.control_ipc_port} 준비가 완료되지 않았습니다"
                        )
                    return True, (
                        f"{_member.serial} Adapter 재시작 + Block Builder 제어 채널 준비 완료 · {message}"
                    )
                except Exception as exc:  # noqa: BLE001 - operator-facing apply result
                    return False, f"{_member.serial}: {type(exc).__name__}: {exc}"

            recipe_validators[robot.key] = validate_member_recipe
            recipe_appliers[robot.key] = apply_member_recipe

        self.web._seer_recipe_paths = recipe_paths
        self.web._seer_recipe_validators = recipe_validators
        self.web._seer_recipe_appliers = recipe_appliers
        first_key = specs[0].key
        self.web._seer_recipes_path = recipe_paths[first_key]
        _bind_seer_recipe_builder(
            self.web,
            validate_recipe=recipe_validators[first_key],
            apply_recipe=recipe_appliers[first_key],
        )
        for spec in specs:
            _SEER_MAP_VIEWS[spec.key]["csrf"] = self.web._csrf
        return self.web

    @property
    def port(self) -> int:
        if self.web is None:
            return self.requested_port
        return self.web.port

    def serve(self) -> int:
        web = self.build_webui()
        _enable_browser_presence(web)
        stop_requested = threading.Event()
        restore_handlers = SeerWebUiApplication._install_shutdown_handlers(
            stop_requested
        )
        web_started = False
        try:
            for trace in self.vda_traces.values():
                trace.start()
            sql_bridge = getattr(web, "_seer_sql_bridge", None)
            if sql_bridge is not None:
                sql_bridge.start()
            from .watchdog_bridge import startup_requested, publish_process
            for member in self.members:
                if not startup_requested(member.controller, member.auto_start):
                    publish_process(member.controller, 'stopped')
                    continue
                ok, message = member.controller.start()
                print(f"[{member.serial}] {message}")
                if not ok:
                    print(f"[{member.serial}] Adapter can be started again from WebUI.")
            if not stop_requested.is_set():
                web.start()
                web_started = True
                _open_or_reuse_browser(web, self.host)
                print(f"SEER Fleet WebUI: http://{self.host}:{web.port}/")
                print(
                    "Managed AMRs: "
                    + ", ".join(member.serial for member in self.members)
                )
                print(f"Fleet runtime: {self.runtime_root}")
                print("Press Ctrl+C once to stop WebUI and every Adapter.")
                SeerWebUiApplication._wait_for_stop(web, stop_requested)
        except KeyboardInterrupt:
            print("\nStopping SEER Fleet WebUI ...", flush=True)
            from .watchdog_bridge import mark_operator_stop
            mark_operator_stop()
            stop_requested.set()
        finally:
            from .watchdog_bridge import preserve_requests
            preserve_requests(web)
            sql_bridge = getattr(web, "_seer_sql_bridge", None)
            if sql_bridge is not None:
                sql_bridge.stop()
            try:
                if web_started:
                    web.stop()
            finally:
                try:
                    for member in reversed(self.members):
                        try:
                            from .watchdog_bridge import shutdown_controller
                            _ok, message = shutdown_controller(member.controller,web)
                            print(f"[{member.serial}] {message}")
                        except Exception as exc:  # keep cleaning the other AMRs
                            print(f"[{member.serial}] stop failed: {exc}")
                finally:
                    try:
                        for trace in self.vda_traces.values():
                            trace.stop()
                    finally:
                        restore_handlers()
        print("SEER Fleet WebUI stopped.")
        return 0
