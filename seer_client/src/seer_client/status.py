"""State polling and SEER-payload-to-JiBot-cache mapping."""

from __future__ import annotations

import asyncio
import json
import math
import os
import time
from pathlib import Path
from typing import TYPE_CHECKING, Any, Mapping, Optional

from .protocol import ApiNumber, ApiPort
from .capabilities import (
    detect_jack_support, detect_jack_support_from_robot_model, jack_model_capability,
)

if TYPE_CHECKING:
    from .client import SeerClient



CONTROLLER_STATUS_SCHEMA = 1


def _recovery_safety(client):
    from .charge_motion import robot_stopped
    from .operator_charge_start import work_active
    now = time.monotonic()
    def fresh(stamp):
        return isinstance(stamp, (int, float)) and 0. <= now-stamp <= 3.
    manager = getattr(client, 'auto_charge', None)
    busy = (work_active(client) or bool(getattr(client, '_motor_recovery_hold', False))
            or bool(getattr(getattr(client, 'motor_recovery', None), 'active', False))
            or bool(getattr(manager, '_external_departure_override', False))
            or bool(getattr(manager, '_charger_cp_departure_requested', False)))
    return dict(stopped=robot_stopped(client) if fresh(getattr(client, '_marker_pose_velocity_at', None)) else None,
                task_idle=(getattr(client, '_task_status', None) in {0,4})
                    if fresh(getattr(client, '_watchdog_task_at', None)) else None,
                busy=busy)



def write_controller_status_cache(path: Path, client: Any) -> None:
    """Publish the direct SEER controller point/state for the WebUI.

    The normal WebUI snapshot is VDA5050 state and its ``lastNodeId`` may lag or
    intentionally differ from Roboshop's direct ``current_station``.  Keep this
    small sidecar so the map can show/use the controller's own point without
    changing the shared adapter.
    """

    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    if not getattr(client,'_controller_instance_id',None):
        import uuid
        client._controller_instance_id=uuid.uuid4().hex
    payload = {
        "schema": CONTROLLER_STATUS_SCHEMA,
        "controller_instance_id": client._controller_instance_id,
        "updated_at": time.time(),
        "current_station": str(getattr(client, "_station", "") or ""),
        "charging": bool(getattr(client, "_charging", False)),
        "charging_sample_seq": int(getattr(client, "_charging_status_seq", 0) or 0),
        "dock_charge": dict(getattr(client, "_dock_charge_status", {}) or {}),
        "dock_coordination": dict(getattr(client, "_dock_flight_status", {}) or {}),
        "dock_soc_policy": dict(getattr(client,'_dock_soc_policy',{}) or {}),
        "motor_restore_soc_decision": dict(getattr(getattr(client,'auto_charge',None),'_motor_restore_soc_decision',{}) or {}),
        "charger_preflight": dict(getattr(getattr(client,'auto_charge',None),'_charger_preflight',{}) or {}),
        "controller_alarms": dict(getattr(client, "_controller_alarms", {}) or {}),
        "motor_fault_recovery": dict(getattr(client, "_motor_recovery_status", {}) or {}),
        "motor_recovery_hold": bool(getattr(client,"_motor_recovery_hold",False)),
        "safety_inputs": {'emergency':getattr(client,'_physical_emergency',None),
                          'driver_emc':getattr(client,'_driver_emergency',None),
                          'soft_emc':getattr(client,'_soft_emergency',None)},
        "target_id": str(getattr(client, "_target_id", "") or ""),
        "controller_task_id": str(getattr(client, "_controller_task_id", "") or ""),
        "task_status": getattr(client, "_task_status", None),
        "recovery_safety": _recovery_safety(client),
        "x": float(getattr(client, "_x", 0.0) or 0.0),
        "y": float(getattr(client, "_y", 0.0) or 0.0),
        "theta": float(getattr(client, "_th", 0.0) or 0.0),
        "robot_model": str(getattr(client, "_robot_model", "") or ""),
        "robot_model_loaded": bool(getattr(client, "_robot_model_loaded", False)),
        "robot_model_query_error": str(getattr(client, "_robot_model_query_error", "") or ""),
        "jack_supported": getattr(client, "_jack_supported", None),
        "jack_model_enabled": getattr(client, "_jack_model_enabled", None),
        "jack_runtime_enabled": getattr(client, "_jack_runtime_enabled", None),
        "jack_capability_reason": str(getattr(client, "_jack_capability_reason", "") or ""),
    }
    auto_charge = getattr(client, "auto_charge", None)
    if auto_charge is not None:
        from .operator_charge_start import work_active
        from .charge_watch_log import diagnostic_status, soc_status
        try:
            dock_do_id = int(getattr(getattr(auto_charge, "config", None), "docked_signal_do", 5))
        except (TypeError, ValueError):
            dock_do_id = 5
        actual_do = None
        try:
            actual_do = auto_charge._actual_do_state(dock_do_id)
        except Exception:
            actual_do = None
        payload.update({
            "auto_charge_enabled": bool(getattr(getattr(auto_charge, "config", None), "enabled", False)),
            "auto_charge_high_soc_watch": dict(getattr(auto_charge,'_high_soc_stop_status',{}) or {}),
            "auto_charge_effective_high_soc": getattr(getattr(auto_charge,'config',None),'high_soc',None),
            "auto_charge_soc_status": soc_status(client, auto_charge),
            "auto_charge_soc_warning": dict(getattr(auto_charge, '_charge_soc_warning', {}) or {}),
            "discharge_alerts": dict(getattr(auto_charge, '_discharge_alerts', {}) or {}),
            "auto_charge_last_log_gap": dict(getattr(auto_charge, '_charge_watch_last_gap', {}) or {}),
            "auto_charge_stop_latched": bool(getattr(getattr(auto_charge,'config',None),'enabled',False)
                and getattr(auto_charge,'_high_soc_stop_latched',False)),
            "auto_charge_external_departure_reason": str(getattr(auto_charge,'_external_departure_reason','') or ''),
            "auto_charge_postdock_motion": dict(getattr(auto_charge,'_postdock_motion_status',{}) or {}),
            "sql_move_handoff": dict(getattr(auto_charge,'_sql_move_handoff',{}) or {}),
            "charger_auto_restore_status": str(getattr(auto_charge, "charger_auto_restore_status", "OFF") or "OFF"),
            "charger_departure_diagnostic": dict(getattr(auto_charge, 'charger_departure_diagnostic', {}) or {}),
            "auto_charge_cycle_active": bool(getattr(auto_charge, "auto_cycle_active", False)),
            "auto_charge_work_active": work_active(client),
            "auto_charge_live_charging": dict(getattr(auto_charge,'_charge_keep_diagnostic',{}) or {}),
            "auto_charge_read_only_status": diagnostic_status(auto_charge),
            "auto_charge_watch_events": list(getattr(auto_charge,'_charge_watch_events',[]) or []),
            "auto_charge_summary_events": list(getattr(auto_charge,'_charge_summary_events',[]) or []),
            "auto_charge_watch_log": str(getattr(auto_charge,'_charge_watch_log_path','') or ''),
            "auto_charge_watch_log_error": str(getattr(auto_charge,'_charge_watch_log_error','') or ''),
            "auto_charge_external_departure_override": bool(
                getattr(auto_charge, "external_departure_override", False)
            ),
            "auto_charge_cp": str(getattr(getattr(auto_charge, "config", None), "charge_cp", "") or ""),
            "auto_charge_cp_location": dict(getattr(auto_charge, '_cp_location_status', {}) or {}),
            "auto_charge_dock_latched": bool(getattr(auto_charge, "dock_latched", False)),
            "auto_charge_dock_signal_state": getattr(auto_charge, "dock_signal_state", None),
            "auto_charge_dock_actual_do": actual_do,
            "auto_charge_decision_reason": str(getattr(auto_charge, "decision_reason", "") or ""),
            "auto_charge_last_off": dict(getattr(auto_charge, 'last_charge_off', {}) or {}),
            "auto_charge_last_off_text": str(getattr(auto_charge, 'last_charge_off_text', '') or '기록 없음'),
            "auto_charge_dock_reason": str(getattr(auto_charge, "dock_status_reason", "") or ""),
            "auto_charge_dock_error": str(getattr(auto_charge, "dock_last_error", "") or ""),
            "auto_charge_post_push_pending": bool(getattr(auto_charge, "post_push_pending", False)),
            "auto_charge_post_push_status": str(getattr(auto_charge, "post_push_status", "") or ""),
        })
        from .vda_position import location
        vda = location(client)
        payload['auto_charge_location_source'] = ('VDA5050' if getattr(getattr(auto_charge, 'config', None), 'mode', '') == 'dock_charge'
                                                  else 'CONTROLLER_LEGACY')
        payload['auto_charge_vda_position_available'] = vda is not None
        payload['auto_charge_vda_current_point'] = vda['last_node_id'] if vda is not None else ''
        # Live numeric diagnostic: always compare the current localized AMR pose
        # with the CP waypoint stored in RoboShop's map, independently of
        # charging=true or a cached charging-position anchor.
        try:
            current = auto_charge._current_pose_native()
            mapped_cp = auto_charge._charge_cp_pose_native()
            cfg = auto_charge.config
            entry_mm = float(cfg.dock_position_tolerance_mm)
            entry_deg = float(cfg.dock_angle_tolerance_deg)
            release_mm = float(cfg.dock_release_position_tolerance_mm)
            release_deg = float(cfg.dock_release_angle_tolerance_deg)
            details = {
                "cp": str(cfg.charge_cp),
                "map_cp": None,
                "amr": None,
                "delta_x_mm": None,
                "delta_y_mm": None,
                "distance_mm": None,
                "delta_angle_deg": None,
                "within_entry": False,
                "entry_mm": entry_mm,
                "entry_deg": entry_deg,
                "release_mm": release_mm,
                "release_deg": release_deg,
                "available": False,
            }
            if mapped_cp is not None:
                details["map_cp"] = {
                    "x_m": round(mapped_cp[0], 6),
                    "y_m": round(mapped_cp[1], 6),
                    "angle_deg": round(math.degrees(mapped_cp[2]), 4),
                }
            if current is not None:
                details["amr"] = {
                    "x_m": round(current[0], 6),
                    "y_m": round(current[1], 6),
                    "angle_deg": round(math.degrees(current[2]), 4),
                }
            if current is None:
                description = "현재 AMR 위치 수신 전"
            elif mapped_cp is None:
                description = f"CP {cfg.charge_cp} 맵 좌표 수신 전"
            else:
                dx_mm = (current[0] - mapped_cp[0]) * 1000.0
                dy_mm = (current[1] - mapped_cp[1]) * 1000.0
                distance_mm = math.hypot(dx_mm, dy_mm)
                delta_angle_deg = math.degrees(auto_charge._wrap_pi(current[2] - mapped_cp[2]))
                details.update({
                    "delta_x_mm": round(dx_mm, 3),
                    "delta_y_mm": round(dy_mm, 3),
                    "distance_mm": round(distance_mm, 3),
                    "delta_angle_deg": round(delta_angle_deg, 4),
                    "available": True,
                    "within_entry": distance_mm <= entry_mm and abs(delta_angle_deg) <= entry_deg,
                })
                description = (
                    f"맵 CP {cfg.charge_cp}: ({mapped_cp[0]:.4f}, {mapped_cp[1]:.4f})m/"
                    f"{math.degrees(mapped_cp[2]):.3f}° · "
                    f"AMR: ({current[0]:.4f}, {current[1]:.4f})m/"
                    f"{math.degrees(current[2]):.3f}° · "
                    f"ΔX={dx_mm:+.2f}mm ΔY={dy_mm:+.2f}mm "
                    f"거리={distance_mm:.2f}mm 각도={delta_angle_deg:+.3f}°"
                )
            payload["auto_charge_cp_pose_detail"] = details
            payload["auto_charge_dock_pose_text"] = description
        except Exception as exc:
            payload["auto_charge_cp_pose_detail"] = {"available": False}
            payload["auto_charge_dock_pose_text"] = f"CP 맵 좌표 진단 실패: {type(exc).__name__}"

    temporary = target.with_name(target.name + ".tmp")
    temporary.write_text(
        json.dumps(payload, ensure_ascii=False, separators=(",", ":")),
        encoding="utf-8",
    )
    os.replace(str(temporary), str(target))


def read_controller_status_cache(
    path: Path, *, max_age_sec: float = 3.0
) -> Optional[Mapping[str, Any]]:
    try:
        payload = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError, TypeError):
        return None
    if not isinstance(payload, Mapping) or payload.get("schema") != CONTROLLER_STATUS_SCHEMA:
        return None
    try:
        age = max(0.0, time.time() - float(payload.get("updated_at", 0.0)))
    except (TypeError, ValueError):
        return None
    if age > float(max_age_sec):
        return None
    return payload

TASK_STATUS_NAMES = {
    0: "Stopped",      # no task
    1: "Waiting",
    2: "Driving",
    3: "Paused",
    4: "Stopped",      # completed
    5: "Failed",
    6: "Canceled",
}


class SeerStatusService:
    """Own state queries and maintain the JiBot-compatible cached attributes."""

    # Retained because the shared adapter and older tests inspect this symbol.
    POLL_QUERIES = (ApiNumber.STATUS_ALL1,)

    STATUS_KEYS = (
        "x", "y", "angle", "confidence", "current_station",
        "battery_level", "charging", "charging_status", "voltage", "current",
        "vx", "vy", "w", "status", "run_status", "running_status",
        "mode", "robot_mode", "operation_mode", "task_status", "target_id",
        "task_id", "task_type", "target_point", "unfinished_path",
        "blocked", "block_reason", "emergency", "driver_emc", "soft_emc",
        "electric", "motor_flag", "motor_enabled", "motor_enable_status",
        "current_map", "maps", "map_names", "DI", "DO",
        "errors", "warnings", "fatals",
    )

    def __init__(self, client: "SeerClient") -> None:
        self.client = client
        self._next_model_query_at = 0.0
        self._model_retry_sec = 10.0
        self._next_alarm_query_at = 0.0
        self._next_task_detail_query_at = 0.0

    async def poll_once(self) -> None:
        conn = self.client._ports.get(ApiPort.STATE)
        if conn is None:
            return
        # API 1100 already contains task, block, emergency and I/O fields.
        # Query it once without laser payloads instead of issuing four rapid
        # requests on the same port every poll cycle.
        response = await conn.request(
            ApiNumber.STATUS_ALL1,
            {
                "keys": list(self.STATUS_KEYS),
                "return_laser": False,
                "return_beams3D": False,
            },
        )
        if isinstance(response, Mapping):
            self.apply(ApiNumber.STATUS_ALL1, response)
            if "DI" in response or "DO" in response:
                self.client.io.cache.update(response)
            # Some older controller builds ignore selected ``keys`` in 1100
            # and omit task/block fields.  Preserve the one-request fast path
            # for current firmware, but fill only the missing groups.  The
            # per-port connection lock and request interval still serialize
            # these fallbacks, avoiding the sequence desync caused by rapid
            # uncoordinated requests.
            missing_task = ('task_status' not in response or not any(
                key in response for key in ('target_id', 'target_point', 'unfinished_path')))
            missing_block = not any(
                key in response for key in ("blocked", "block_reason")
            )
            manager = getattr(self.client, 'auto_charge', None)
            if getattr(getattr(manager, 'config', None), 'enabled', False):
                from .charge_feedback import refresh_soc
                await refresh_soc(manager, periodic=True)
            detailed_task = bool(getattr(getattr(manager, 'config', None), 'charger_ip', '') and (
                getattr(self.client, '_charging', False) or getattr(manager, '_charger_cp_departure_requested', False)
                or getattr(manager, '_dock_latched', False) or getattr(manager, '_dock_charge_verified', False)
                or getattr(manager, '_manual_dock_charge_signal_armed', False)))
            detailed_due = (detailed_task and not str(response.get('task_id') or '').strip()
                            and time.monotonic() >= self._next_task_detail_query_at)
            supplemental = []
            if missing_task or detailed_due:
                self._next_task_detail_query_at = time.monotonic() + 2.0
                supplemental.append(ApiNumber.STATUS_TASK)
            if missing_block:
                supplemental.append(ApiNumber.STATUS_BLOCK)
            for api in supplemental:
                extra = await conn.request(api, {})
                if isinstance(extra, Mapping):
                    self.apply(api, extra)

            # Older 1100 firmware omits alarm keys. Poll the vendor alarm API
            # at a bounded rate so RoboShop-only errors can also be handled.
            auto_charge = getattr(self.client, "auto_charge", None)
            charge_cp = getattr(getattr(auto_charge, "config", None), "charge_cp", "")
            departure_candidate = bool(charge_cp and (
                str(getattr(self.client, "_station", "") or "").strip() == charge_cp
                or getattr(auto_charge, "_external_departure_override", False)))
            monitor_charger = bool(getattr(getattr(auto_charge, 'config', None), 'charger_ip', ''))
            monitor_motor = bool(getattr(getattr(self.client, 'motor_recovery', None), 'enabled', False))
            missing_motor_alarms = monitor_motor and not all(key in response for key in ('errors', 'fatals'))
            if missing_motor_alarms or ((departure_candidate or monitor_charger) and not any(key in response for key in ("errors", "fatals", "alarms"))):
                now = time.monotonic()
                if now >= self._next_alarm_query_at:
                    self._next_alarm_query_at = now + (.25 if monitor_motor else 2.0)
                    try:
                        alarms = await conn.request(ApiNumber.STATUS_ALARM, {})
                        if isinstance(alarms, Mapping):
                            self.apply(ApiNumber.STATUS_ALARM, alarms)
                    except (OSError, ValueError, RuntimeError, EOFError):
                        pass  # retain last observation; no invented alarm

            # robot.model is not part of status-all (1100).  SEER exposes it
            # through the dedicated status-model request 1500.  Resolve it once
            # per connection (retrying non-fatally on older/busy controllers) so
            # Jack capability does not stay in the UI's indeterminate state.
            if (
                not bool(getattr(self.client, "_robot_model_loaded", False))
                and bool(getattr(self.client, "_robot_model_query_error", ""))
            ):
                now = time.monotonic()
                if now >= self._next_model_query_at:
                    await self._refresh_robot_model(conn)

            cache_path = str(os.getenv("SEER_STATUS_CACHE_PATH", "") or "").strip()
            if cache_path:
                try:
                    await asyncio.to_thread(
                        write_controller_status_cache, Path(cache_path), self.client
                    )
                except OSError:
                    pass

    async def _refresh_robot_model(self, conn: Any) -> Mapping[str, Any]:
        self._next_model_query_at = time.monotonic() + self._model_retry_sec
        try:
            # API 1500 request body is empty by protocol definition.
            response = await conn.request(ApiNumber.STATUS_MODEL, {})
        except Exception as exc:
            self.client._robot_model_query_error = str(exc)
            return {}
        if not isinstance(response, Mapping) or not response:
            self.client._robot_model_query_error = "API 1500 returned an empty robot.model"
            return {}

        model, _ = detect_jack_support_from_robot_model(response)
        model_enabled, model_reason = jack_model_capability(response)
        self.client._robot_model = model
        self.client._robot_model_loaded = True
        self.client._robot_model_query_error = ""
        from .motor_recovery import walk_motor_names
        self.client._walk_motor_names = walk_motor_names(response)
        self.client._jack_model_enabled = model_enabled

        # API 1027 is the controller's explicit Jack runtime/capability status.
        # It includes ``jack_enable`` which matches RoboShop's enabled/forbidden
        # state.  Final support requires BOTH the model device and API 1027 to
        # say Jack is enabled.  Any unknown/failure is fail-safe disabled.
        runtime_enabled = None
        runtime_reason = "API 1027 Jack 상태 미확인"
        try:
            jack_status = await conn.request(ApiNumber.STATUS_JACK, {})
        except Exception as exc:
            jack_status = {}
            runtime_reason = f"API 1027 조회 실패: {exc}"
        if isinstance(jack_status, Mapping) and jack_status:
            try:
                ret_code = int(jack_status.get("ret_code", 0) or 0)
            except (TypeError, ValueError):
                ret_code = -1
            if ret_code != 0:
                runtime_reason = str(jack_status.get("err_msg", "") or f"API 1027 ret_code={ret_code}")
            elif isinstance(jack_status.get("jack_enable"), bool):
                runtime_enabled = bool(jack_status.get("jack_enable"))
                runtime_reason = f"API 1027 jack_enable={str(runtime_enabled).lower()}"

        self.client._jack_runtime_enabled = runtime_enabled
        self.client._jack_supported = bool(model_enabled is True and runtime_enabled is True)
        if model_enabled is not True:
            self.client._jack_capability_reason = model_reason
        elif runtime_enabled is not True:
            self.client._jack_capability_reason = runtime_reason
        else:
            self.client._jack_capability_reason = f"{model_reason} · {runtime_reason}"
        return response

    async def get_robot_model(self) -> Mapping[str, Any]:
        conn = self.client._ports.get(ApiPort.STATE)
        if conn is None:
            self.client._robot_model_query_error = "STATE port is not connected"
            return {}
        return await self._refresh_robot_model(conn)

    async def query(self, command: str, api: ApiNumber) -> Mapping[str, Any]:
        response = await self.client.send_command(command)
        if isinstance(response, Mapping):
            self.apply(api, response)
            return response
        return {}

    def apply(self, api_number: int, payload: Mapping[str, Any]) -> None:
        api = int(api_number)
        combined = api in (int(ApiNumber.STATUS_INFO), int(ApiNumber.STATUS_ALL1))

        if combined and not bool(getattr(self.client, "_robot_model_loaded", False)):
            # Compatibility only.  The authoritative capability decision comes
            # from dedicated API 1500 robot.model.  Do not overwrite it later
            # with a generic status field or a model-name heuristic.
            model, jack_supported = detect_jack_support(payload)
            if model:
                self.client._robot_model = model
            if jack_supported is not None:
                self.client._jack_supported = jack_supported

        if combined or api == int(ApiNumber.STATUS_LOC):
            self._apply_location(payload)
        if combined or api == int(ApiNumber.STATUS_BATTERY):
            self._apply_battery(payload, api=api)
            if not combined or any(key in payload for key in ('charging','charging_status','current','voltage')):
                from .charge_watch_log import note_amr
                note_amr(self.client,payload,api=api)
        if combined and ('DO' in payload or 'do' in payload):
            from .charge_watch_log import note_do2
            note_do2(self.client,payload,api=api)
        if combined or api == int(ApiNumber.STATUS_SPEED):
            self._apply_speed(payload)
        if combined or api == int(ApiNumber.STATUS_RUN):
            self._apply_run_state(payload)
        if combined or api == int(ApiNumber.STATUS_MODE):
            self._apply_mode(payload)
        if combined or api == int(ApiNumber.STATUS_TASK):
            self._apply_task(payload)
        if combined or api == int(ApiNumber.STATUS_BLOCK):
            self._apply_block(payload)
        if combined or api == int(ApiNumber.STATUS_EMERGENCY):
            self._apply_emergency(payload)
        if combined or api == int(ApiNumber.STATUS_MAP):
            self._apply_map(payload)
        if combined or api == int(ApiNumber.STATUS_ALARM):
            alarm_keys = ("errors", "warnings", "fatals", "alarms")
            if any(key in payload for key in alarm_keys):
                previous = getattr(self.client, '_controller_alarms', {}) or {}
                # Omitted groups in partial 1100 responses are not proof that
                # a prior error disappeared. Only explicit empty groups clear it.
                self.client._controller_alarms = {
                    key: (payload[key] if key in payload and (key == 'alarms' or isinstance(payload[key], list))
                          else previous.get(key, [])) for key in alarm_keys}
                self.client._controller_alarms_at = time.monotonic()
                from .motor_recovery import has_motor_fault
                self.client._motor_fault_present = has_motor_fault(self.client._controller_alarms)
                if all(isinstance(payload.get(key), list) for key in ('errors', 'fatals')):
                    self.client._motor_alarm_sample_at = time.monotonic()
                # An alarm-only update must not require unrelated emergency
                # fields or invent their state on partial status consumers.
                safety = getattr(self.client, '_robot_safety', None)
                if isinstance(safety, Mapping):
                    self.client._robot_safety = {**safety,
                        'motor_error': bool(self.client._motor_fault_present),
                        'motor_recovery_hold': bool(getattr(self.client,'_motor_recovery_hold',False)
                            or getattr(getattr(self.client,'motor_recovery',None),'active',False))}
                    self.client._robot_safety_last_update = time.monotonic()

        recovery = getattr(self.client, 'motor_recovery', None)
        if recovery is not None:
            recovery.note_fault()
            recovery.outputs.observe(payload)
            # Start at the alarm observation, without waiting for map/model,
            # task fallbacks or a disk status-cache write to complete.
            if getattr(self.client, '_running', False):
                recovery.observe()

    def _apply_location(self, payload: Mapping[str, Any]) -> None:
        c = self.client
        if "x" in payload:
            c._x = c.position_from_native(float(payload["x"]))
        if "y" in payload:
            c._y = c.position_from_native(float(payload["y"]))
        if "angle" in payload:
            c._th = c.angle_from_native(float(payload["angle"]))
        if all(key in payload for key in ("x", "y", "angle")):
            c._location_known = True
        if "current_station" in payload:
            c._station = str(payload.get("current_station") or "")
        confidence = payload.get("confidence", payload.get("localization_score"))
        if confidence is not None:
            c._localization_score = float(confidence)

    def _apply_battery(self, payload: Mapping[str, Any], *, api: int | None = None) -> None:
        if payload.get('ret_code',0) not in (0,None):return
        c = self.client
        level = payload.get("battery_level")
        now = time.monotonic()
        from .charge_feedback import SOC_DIRECT_PREFERENCE_S
        config = getattr(getattr(c, 'auto_charge', None), 'config', None)
        direct_at = getattr(c, '_battery_last_direct_at', 0.)
        if (api in (ApiNumber.STATUS_INFO, ApiNumber.STATUS_ALL1) and getattr(config, 'enabled', False)
                and direct_at > 0. and now - direct_at <= SOC_DIRECT_PREFERENCE_S):
            level = None  # Keep current charging fields from 1100, but prefer the dedicated SOC.
        if level is not None:
            try:
                numeric_level = float(level) if not isinstance(level, bool) else float('nan')
            except (TypeError, ValueError):
                numeric_level = float("nan")
            candidate = numeric_level * 100.0 if 0.0 <= numeric_level <= 1.0 else numeric_level
            if math.isfinite(candidate) and 0.0 <= candidate <= 100.0:
                if api == ApiNumber.STATUS_BATTERY:
                    c._battery_last_direct_at = now
                previous = c._battery if bool(getattr(c, "_battery_known", False)) else None
                last_at = float(getattr(c, "_battery_last_accepted_at", 0.0) or 0.0)
                accept = previous is None
                if previous is not None:
                    jump = abs(float(candidate) - float(previous))
                    # A real SOC cannot jump by many percentage points in a
                    # fraction of a second. SEER status can occasionally emit a
                    # one-frame fallback (for example 90 -> 100 -> 90). Hold the
                    # previous SOC until a large new value is stable for several
                    # samples, while still allowing reconnects after a long gap.
                    if jump <= 3.0 or (last_at > 0.0 and now - last_at >= 30.0):
                        accept = True
                    else:
                        pending = getattr(c, "_battery_pending_candidate", None)
                        pending_count = int(getattr(c, "_battery_pending_count", 0) or 0)
                        pending_since = float(getattr(c, "_battery_pending_since", 0.0) or 0.0)
                        if pending is not None and abs(float(candidate) - float(pending)) <= 0.5:
                            pending_count += 1
                        else:
                            pending = float(candidate)
                            pending_count = 1
                            pending_since = now
                        c._battery_pending_candidate = float(pending)
                        c._battery_pending_count = pending_count
                        c._battery_pending_since = pending_since or now
                        if pending_count >= 3 or now - (pending_since or now) >= 1.0:
                            accept = True
                if accept:
                    c._battery = float(candidate)
                    c._battery_known = True
                    c._battery_last_accepted_at = now
                    c._battery_last_accepted_api = api
                    c._battery_pending_candidate = None
                    c._battery_pending_count = 0
                    c._battery_pending_since = 0.0
        if "charging" in payload or "charging_status" in payload:
            from .charge_feedback import charging_value
            value=charging_value(payload.get("charging",payload.get("charging_status")))
            if value is not None:
                c._charging=value
                c._charging_status_seq = int(getattr(c, "_charging_status_seq", 0) or 0) + 1
                c._charging_status_at = time.monotonic()
            if value is True:
                # Keep evidence of a brief true sample even if a following
                # false update arrives before the mode-3 motion loop resumes.
                c._charging_last_true_seq = c._charging_status_seq
        if "voltage" in payload:
            c._battery_voltage = float(payload["voltage"])
        if "current" in payload:
            c._battery_current = float(payload["current"])

    def _apply_speed(self, payload: Mapping[str, Any]) -> None:
        c = self.client
        for source, target in (("vx", "_vx"), ("vy", "_vy")):
            if source in payload:
                setattr(c, target, c.position_from_native(float(payload[source])))
        if "w" in payload:
            c._w = c.angle_from_native(float(payload["w"]))
        if 'vx' in payload and 'vy' in payload:
            c._speed = c.position_from_native(math.hypot(float(payload['vx']), float(payload['vy'])))
        if all(key in payload and math.isfinite(float(payload[key])) for key in ('vx', 'vy', 'w')):
            c._marker_pose_velocity_at = time.monotonic()
        manager=getattr(c,'auto_charge',None)
        if manager is not None:
            from .postdock_motion import observe_received
            observe_received(manager,payload)

    def _apply_run_state(self, payload: Mapping[str, Any]) -> None:
        c = self.client
        for key in ("status", "run_status", "running_status"):
            if key in payload:
                c._status = str(payload[key])
                break
        for key in ("motor_flag", "motor_enabled", "motor_enable_status"):
            if key in payload:
                c._motor_flag = bool(payload[key])
                c._motor_flag_source = key
                break
        self._refresh_safety_cache()

    def _apply_mode(self, payload: Mapping[str, Any]) -> None:
        c = self.client
        for key in ("mode", "robot_mode", "operation_mode"):
            if key in payload:
                c._mode = str(payload[key])
                break

    def _apply_task(self, payload: Mapping[str, Any]) -> None:
        c = self.client
        previous_target = str(getattr(c, '_target_id', '') or '')
        previous_task_id = str(getattr(c, '_controller_task_id', '') or '')
        task_id = str(payload.get('task_id') or '').strip()
        if task_id:
            c._controller_task_id = task_id
        if "target_id" in payload:
            c._target_id = str(payload["target_id"] or "")
        if "task_status" not in payload:
            return
        raw_status = payload["task_status"]
        try:
            task_status: Any = int(raw_status)
        except (TypeError, ValueError):
            task_status = raw_status
        c._task_status = task_status
        c._watchdog_task_at = time.monotonic()
        goal = self._navigation_goal(payload)
        if goal is not None:
            previous_goal = getattr(c, '_controller_navigation_goal', None)
            if previous_goal is None and previous_target:
                previous_goal = {'kind': 'station', 'target': previous_target}
            c._controller_navigation_goal = goal
            observe_goal = getattr(getattr(c, 'auto_charge', None), 'observe_navigation_goal', None)
            if callable(observe_goal):
                observe_goal(previous_goal, goal, task_status)
        observe = getattr(getattr(c, 'auto_charge', None), 'observe_navigation_task', None)
        if callable(observe) and ('target_id' in payload or 'task_id' in payload):
            observe(previous_target, c._target_id, task_status,
                    previous_task_id=previous_task_id,
                    task_id=str(getattr(c, '_controller_task_id', '') or ''))
        c._status = TASK_STATUS_NAMES.get(task_status, str(raw_status))
        if task_status in (1, 2, 3):
            c._station = ""
        elif task_status == 4:
            c._station = c._target_id or c._pending_station
            c._pending_station = ""
        elif task_status in (5, 6):
            c._pending_station = ""

    @staticmethod
    def _navigation_goal(payload):
        try:
            kind = int(payload.get('task_type', -1))
        except (TypeError, ValueError):
            return None
        if kind == 1:
            point = payload.get('target_point')
            if not isinstance(point, (list, tuple)) or len(point) != 3:
                return None
            try:
                pose = tuple(float(v) for v in point)
            except (TypeError, ValueError):
                return None
            if all(math.isfinite(v) for v in pose):
                return {'kind': 'coordinate', 'pose': pose}
        if kind in (2, 3):
            target = payload.get('target_id')
            if isinstance(target, str) and target.strip():
                return {'kind': 'station', 'target': target.strip()}
        if kind in (3, 4):
            path = payload.get('unfinished_path')
            if isinstance(path, list) and path and all(isinstance(v, str) and v.strip() for v in path):
                # Remaining route shrinks during progress. Its final station
                # identifies the destination without inventing a new request.
                return {'kind': 'station', 'target': path[-1].strip()}
        return None

    def _apply_block(self, payload: Mapping[str, Any]) -> None:
        c = self.client
        if "blocked" in payload:
            c._blocked = bool(payload["blocked"])
            c._brake = c._blocked
            if c._blocked:
                c._status = "#brake"
            elif c._status == "#brake":
                c._status = TASK_STATUS_NAMES.get(c._task_status, "Stopped")
        if "block_reason" in payload:
            c._block_reason = str(payload["block_reason"] or "")
        self._refresh_safety_cache()

    def _apply_emergency(self, payload: Mapping[str, Any]) -> None:
        c = self.client
        if "emergency" in payload:
            c._physical_emergency = bool(payload["emergency"])
        if "driver_emc" in payload:
            c._driver_emergency = bool(payload["driver_emc"])
        if "soft_emc" in payload:
            c._soft_emergency = bool(payload["soft_emc"])
        if "electric" in payload:
            c._electric_state = bool(payload["electric"])
            # Some SEER 3.4 firmware reports electric=false while AUTO motion
            # is still accepted. Explicit motor_* fields remain authoritative.
            explicit_motor_keys = ("motor_flag", "motor_enabled", "motor_enable_status")
            if not any(key in payload for key in explicit_motor_keys):
                c._motor_flag = c._electric_state
                c._motor_flag_source = "electric"
        c._emergency = bool(
            c._physical_emergency or c._driver_emergency or c._soft_emergency
        )
        self._refresh_safety_cache()

    def _refresh_safety_cache(self) -> None:
        c = self.client
        if c._physical_emergency:
            system_status = "estop pressed"
        elif c._soft_emergency or c._driver_emergency:
            system_status = "enter estop"
        elif c._blocked:
            system_status = "#brake"
        else:
            system_status = "normal"
        c._robot_safety = {
            "system_status": system_status,
            "hmi_estop": c._physical_emergency,
            "pc_estop": bool(c._soft_emergency or c._driver_emergency),
            "motor_error": bool(getattr(c, '_motor_fault_present', False)),
            "motor_recovery_hold": bool(getattr(c, '_motor_recovery_hold', False)
                                or getattr(getattr(c, 'motor_recovery', None), 'active', False)),
            "motor_enable": bool(c._motor_flag),
        }
        c._robot_safety_last_update = time.monotonic()

    def _apply_map(self, payload: Mapping[str, Any]) -> None:
        c = self.client
        if "current_map" in payload:
            c._current_map = str(payload["current_map"] or "")
        maps = payload.get("maps", payload.get("map_names"))
        if isinstance(maps, list):
            c._available_maps = list(maps)

    async def get_robot_info(self) -> Mapping[str, Any]:
        response = await self.client.send_command(
            "query_status_all",
            keys=list(self.STATUS_KEYS),
            return_laser=False,
            return_beams3D=False,
        )
        if isinstance(response, Mapping):
            self.apply(ApiNumber.STATUS_ALL1, response)
            if "DI" in response or "DO" in response:
                self.client.io.cache.update(response)
            return response
        return {}

    async def get_location(self) -> Mapping[str, Any]:
        return await self.query("query_location", ApiNumber.STATUS_LOC)

    async def get_battery(self) -> Mapping[str, Any]:
        return await self.query("query_battery", ApiNumber.STATUS_BATTERY)

    async def get_speed(self) -> Mapping[str, Any]:
        response = await self.client.send_command('query_speed')
        if not isinstance(response, Mapping) or response.get('ret_code', 0) not in (0, None):
            raise ValueError('invalid API1005 speed response')
        try:
            valid = all(key in response and math.isfinite(float(response[key])) for key in ('vx', 'vy', 'w'))
        except (TypeError, ValueError, OverflowError):
            valid = False
        if not valid:
            raise ValueError('API1005 requires finite vx/vy/w')
        self.apply(ApiNumber.STATUS_SPEED, response)
        return response

    async def get_task(self) -> Mapping[str, Any]:
        return await self.query("query_task", ApiNumber.STATUS_TASK)

    async def get_blocked(self) -> Mapping[str, Any]:
        return await self.query("query_block", ApiNumber.STATUS_BLOCK)

    async def get_emergency(self) -> Mapping[str, Any]:
        return await self.query("query_emergency", ApiNumber.STATUS_EMERGENCY)

    async def get_map(self) -> Mapping[str, Any]:
        return await self.query("query_map", ApiNumber.STATUS_MAP)

    async def get_motor_state(self) -> Optional[bool]:
        await self.get_robot_info()
        return self.client._motor_flag
