"""Shared, guarded LM approach -> charge-enable DO -> camera dock flow.

Modes 1/2 enable charging immediately before camera docking. Mode 3 waits
for camera PASS, verifies DO2, requests charger MANUAL/START, then drives to
the camera ΔZ endpoint independently of charging. An incomplete or cancelled docking releases the output. No safety
scanner muting or motor override is performed here.
"""
from __future__ import annotations

import asyncio
import math
import time
from typing import Any, Awaitable, Callable, Optional


from .motor_recovery import motor_motion_action
from .charge_watch_log import trace, record

class DockChargeError(RuntimeError):
    """A charge docking sequence did not finish successfully."""


def _is_emergency(vehicle: Any) -> bool:
    return bool(getattr(vehicle, "_emergency", False)
                or getattr(vehicle, "_motor_fault_present", False)
                or getattr(getattr(vehicle, "motor_recovery", None), "active", False))


def _landmark_pose_error(vehicle: Any, landmark: str) -> Optional[tuple[float, float]]:
    """Live AMR/map-landmark error in mm/degrees; None is NOT an arrival.

    SEER ``_map_nodes`` may be in configured display units, while raw smap
    coordinates are native metres/radians. Never assume default 0,0,0 is a
    localized pose. Used only to decide whether to skip a normal navigation.
    """
    if not bool(getattr(vehicle, "_location_known", False)):
        return None
    try:
        x = float(vehicle.position_to_native(float(vehicle._x)))
        y = float(vehicle.position_to_native(float(vehicle._y)))
        th = float(vehicle.angle_to_native(float(vehicle._th)))
        nodes = getattr(vehicle, "_map_nodes", None)
        node = nodes.get(landmark) if isinstance(nodes, dict) else None
        if isinstance(node, (tuple, list)) and len(node) >= 3:
            gx = float(vehicle.position_to_native(float(node[0])))
            gy = float(vehicle.position_to_native(float(node[1])))
            ga = float(vehicle.angle_to_native(float(node[2])))
        else:
            raw = getattr(vehicle, "_map_raw", {})
            points = raw.get("advancedPointList", []) if isinstance(raw, dict) else []
            point = next((item for item in points
                          if isinstance(item, dict) and str(item.get("instanceName", "")).strip() == landmark), None)
            if not isinstance(point, dict) or not isinstance(point.get("pos"), dict):
                return None
            gx = float(point["pos"]["x"])
            gy = float(point["pos"]["y"])
            ga = float(point.get("dir", 0.0))
        if not all(math.isfinite(v) for v in (x, y, th, gx, gy, ga)):
            return None
        angle_deg = abs(math.degrees((th - ga + math.pi) % (2 * math.pi) - math.pi))
        return (math.hypot(x-gx, y-gy) * 1000.0, angle_deg)
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
        return None


def _landmark_arrival(vehicle: Any, landmark: str, method: str,
                      distance_mm: float, angle_deg: float) -> tuple[bool, str, Optional[tuple[float, float]]]:
    if method == 'vda':
        from .vda_position import point_match
        matched, source, error = point_match(vehicle, landmark, distance_mm, angle_deg)
        if source == 'VDA_POSITION_UNAVAILABLE':
            raise DockChargeError('VDA_POSITION_UNAVAILABLE: VDA 위치 수신 전 · 이동/도킹 대기')
        return matched, source, error
    station = str(getattr(vehicle, "_station", "") or "").strip()
    name_match = station == landmark
    error = _landmark_pose_error(vehicle, landmark)
    pose_match = error is not None and error[0] <= distance_mm and error[1] <= angle_deg
    if method == "station":
        return name_match, "controller_current_station", error
    if method == "pose":
        if error is None:
            raise DockChargeError("LANDMARK_POSE_UNAVAILABLE: 맵 목표 좌표 또는 AMR 실시간 위치 없음")
        return pose_match, "roboshop_map_pose", error
    if method == "station_and_pose":
        if error is None:
            raise DockChargeError("LANDMARK_POSE_UNAVAILABLE: 이름+위치 확인에 필요한 실시간 맵 위치 없음")
        return name_match and pose_match, "station_and_map_pose", error
    if method == "station_or_pose":
        return name_match or pose_match, "station_or_map_pose", error
    raise DockChargeError(f"invalid arrival check method: {method}")


from .dock_charge_policy import docking_attempt

@motor_motion_action
@docking_attempt
@trace(None)
async def run_dock_charge(
    vehicle: Any,
    *,
    landmark: str = "LM1",
    charge_do: int = 2,
    dock_mode: str = "marker",
    max_runtime_s: float = 300.0,
    charging_timeout_s: float = 100.0,
    post_charge_push_distance_mm: float = 2.0,
    post_charge_push_speed_mps: float = 0.02,
    post_charge_target_dz_mm: float | None = -19.5,
    arrival_check_mode: str = "station",
    arrival_tolerance_mm: float = 75.0,
    arrival_angle_deg: float = 5.0,
    if_at_landmark: str = "dock",
    if_elsewhere: str = "navigate",
    action_id: str = "seer-dock-charge",
    camera_only: bool = False,
    contact_push_max_mm: Optional[float] = None,  # legacy argument; intentionally ignored
    dock_runner: Optional[Callable[..., Awaitable[Any]]] = None,
    report: Optional[Callable[[str], Any]] = None,
    on_camera_aligned: Optional[Callable[[], Any]] = None,
    before_charge_enable: Optional[Callable[[], Awaitable[Any]]] = None,
) -> str:
    """Navigate/align camera; charge-on timing depends on docking mode.

    Modes 1/2 assert DO before camera docking. Mode 3 asserts and verifies
    DO2 only after camera PASS, immediately before continuous IMU-guided
    contact creep to the configured camera ΔZ endpoint, independent of charging.
    Explicit target=None SDK calls retain legacy seating after first charging.
    Failures and cancellations release DO. Success requires
    camera alignment, the configured endpoint/stop, and current charging=true.
    Modes 1/2 and explicit legacy distance calls retain their cycle sample gate.
    """
    landmark = str(landmark or "").strip()
    requested_dock_mode=dock_mode
    heading_plan=None
    if dock_mode=='marker_heading_align':
        from .heading_docking import load_plan
        heading_plan=load_plan(vehicle)  # Freeze the saved heading before any command.
        dock_mode='marker_charge_creep'
        camera_only=False
        arrival_check_mode='vda'
        arrival_angle_deg=180.  # Entry position is checked separately from the requested heading.
    if not landmark or len(landmark) > 80:
        raise DockChargeError("dock_charge requires a valid approach landmark")
    if dock_mode not in ("classic", "marker", "marker_charge_creep", "marker_pin_insert", "marker_two_stage", "marker_reapproach"):
        raise DockChargeError("dock_mode must be classic, marker, marker_charge_creep, marker_pin_insert or marker_two_stage")
    if camera_only and dock_mode not in ("marker_charge_creep", "marker_pin_insert", "marker_two_stage", "marker_reapproach"):
        raise DockChargeError("camera_only is available only for marker_charge_creep")
    # Legacy contact_push_max_mm is accepted for old saved Actions/recipes, but
    # mode 3 uses the optical endpoint, total time and safety interlocks.
    if not 0 <= int(charge_do) <= 255:
        raise DockChargeError("charge_do must be in 0..255")
    if not 1.0 <= float(max_runtime_s) <= 1800.0:
        raise DockChargeError("max_runtime_s must be in 1..1800")
    if not 1.0 <= float(charging_timeout_s) <= 300.0:
        raise DockChargeError("charging_timeout_s must be in 1..300")
    if not math.isfinite(float(post_charge_push_distance_mm)) or not 0.0 <= float(post_charge_push_distance_mm) <= 20.0:
        raise DockChargeError("post_charge_push_distance_mm must be 0..20 mm")
    post_charge_push_distance_mm = float(post_charge_push_distance_mm)
    if not math.isfinite(float(post_charge_push_speed_mps)) or not .001 <= float(post_charge_push_speed_mps) <= .02:
        raise DockChargeError('post_charge_push_speed_mps must be 0.001..0.02 m/s (1..20 mm/s)')
    post_charge_push_speed_mps = float(post_charge_push_speed_mps)
    # Explicit None retains the old SDK distance policy for legacy callers.
    # UI/AutoCharge/SQL all supply the new finite camera endpoint by default.
    if post_charge_target_dz_mm is not None:
        post_charge_target_dz_mm = float(post_charge_target_dz_mm)
        if not math.isfinite(post_charge_target_dz_mm) or not -100. <= post_charge_target_dz_mm <= 0.:
            raise DockChargeError('post_charge_target_dz_mm must be -100..0 mm')
    if dock_mode == "marker_pin_insert" and post_charge_target_dz_mm is None:
        raise DockChargeError("mode 4 requires a finite camera ΔZ endpoint")
    current_charge_completion = dock_mode in ("marker_two_stage", "marker_reapproach") or (dock_mode in ("marker_charge_creep", "marker_pin_insert") and post_charge_target_dz_mm is not None)
    if arrival_check_mode not in ("station", "pose", "station_and_pose", "station_or_pose", "vda"):
        raise DockChargeError("arrival_check_mode must be station, pose, station_and_pose, station_or_pose or vda")
    if if_at_landmark not in ("dock", "navigate"):
        raise DockChargeError("if_at_landmark must be dock or navigate")
    if if_elsewhere not in ("navigate", "fail"):
        raise DockChargeError("if_elsewhere must be navigate or fail")
    if not math.isfinite(float(arrival_tolerance_mm)) or not 1.0 <= float(arrival_tolerance_mm) <= 1000.0:
        raise DockChargeError("arrival_tolerance_mm must be 1..1000")
    if not math.isfinite(float(arrival_angle_deg)) or not 0.1 <= float(arrival_angle_deg) <= 180.0:
        raise DockChargeError("arrival_angle_deg must be 0.1..180")
    if getattr(vehicle, "_dock_charge_in_progress", False):
        raise DockChargeError("another dock_charge is active")
    if _is_emergency(vehicle):
        raise DockChargeError("emergency stop is active")
    if getattr(vehicle, "_charging", False):
        from .dock_charge_policy import existing_cp_charge
        existing=await existing_cp_charge(vehicle)
        if existing:return existing
        raise DockChargeError("robot is already reporting charging; stop charging before a new docking move")
    if not getattr(vehicle, "navigation", None) or not getattr(vehicle, "io", None):
        raise DockChargeError("SEER navigation or IO is unavailable")

    manager = getattr(vehicle, "auto_charge", None)
    recovery = getattr(vehicle, 'motor_recovery', None)
    motor_fault_token = (getattr(recovery, 'fault_serial', 0), getattr(recovery, 'operator_stop_serial', 0))
    docked_signal_id = getattr(getattr(manager, "config", None), "docked_signal_do", 5)
    if int(charge_do) == int(docked_signal_id):
        raise DockChargeError("charge DO must differ from DO5 docked indicator")

    reapproach_plan = None
    if dock_mode == "marker_reapproach":
        from .reapproach_docking import load_plan
        reapproach_plan = load_plan(vehicle)
    two_stage_plan = None
    if dock_mode == "marker_two_stage":
        from .two_stage_docking import load_plan
        two_stage_plan = load_plan(vehicle, speed_cap_mps=post_charge_push_speed_mps)  # Check BOTH goals before motion.
    vehicle._dock_charge_in_progress = True
    if two_stage_plan is not None:
        vehicle._mode5_stage1_action = ""
        vehicle._mode5_stage2_pending = True
    if manager is not None:
        # A new physical approach must not inherit an old "verified" latch
        # that could reassert DO2 before reaching the approach landmark.
        manager._dock_charge_verified = False
    last_arrival = {"current_station": "", "at_landmark": None, "source": "", "pose_error_mm": None,
                    "pose_angle_error_deg": None, "branch": ""}
    navigating = False
    charge_on = False
    manual_charger_started = False
    if dock_mode=='marker_charge_creep':
        vehicle._mode3_early_charger=None
    camera_dz_observer_started = False
    started_at = time.time()
    started_mono = time.monotonic()
    contact_started = None
    diagnostics = {"operation": "PRECHECK", "recovery_count": 0,
                   "requested_dock_mode": requested_dock_mode,
                   "last_timeout": "", "failed_stage": "", "exception_type": "",
                   "commanded_mm": 0.0, "observed_mm": 0.0,
                   "charging_contact_seen": False,
                   "feedback_confirmation_timeout_s": 3.0 if current_charge_completion else None,
                   "charging_confirmation_policy": ('CURRENT_CHARGING' if current_charge_completion else 'NEW_CYCLE_SAMPLE'),
                   "post_charge_push_target_mm": (post_charge_push_distance_mm if post_charge_target_dz_mm is None else None) if dock_mode in ("marker_charge_creep", "marker_pin_insert", "marker_two_stage", "marker_reapproach") else 0.0,
                   "post_charge_push_commanded_mm": 0.0,
                   "post_charge_push_measured_mm": 0.0,
                   "post_charge_target_dz_mm": post_charge_target_dz_mm,
                   "post_charge_current_dz_mm": None,
                   "post_charge_completion_basis": ('CAMERA_DZ' if post_charge_target_dz_mm is not None else 'SEER_XY'),
                   "post_charge_push_speed_mps": post_charge_push_speed_mps,
                   "post_charge_push_measurement_source": 'CURRENT_CAMERA_PNP_DZ' if post_charge_target_dz_mm is not None else 'SEER_API1004',
                   "post_charge_push_completed": False}

    if two_stage_plan is not None:
        diagnostics.update(two_stage_version="TWO_STAGE_V26", two_stage_phase=1,
            two_stage_entry_aligned=False, two_stage_final_aligned=False,
            two_stage_second_speed_cap_mm_s=two_stage_plan["speed_cap_mps"]*1000.,
            post_charge_completion_basis="TWO_STAGE_FINAL_MARKER",
            post_charge_target_dz_mm=None, post_charge_push_target_mm=None)

    if reapproach_plan is not None:
        vehicle._mode6_entry_power=None
        diagnostics.update(reapproach_phase="APPROACH_TO_TRIGGER", reapproach_return_count=0,
            reapproach_trigger_dz_mm=reapproach_plan["trigger_dz_mm"],
            reapproach_return_verified=False, post_charge_completion_basis="REAPPROACH_FINAL_MARKER",
            post_charge_target_dz_mm=None, post_charge_push_target_mm=None)

    def publish(state: str, stage: str, message: str, *, code: str = "") -> None:
        if current_charge_completion:
            from .mode3_output_guard import mode3_output_diagnostic
            diagnostics['mode3_output_owner'] = mode3_output_diagnostic(vehicle)
        vehicle._dock_charge_status = {
            "state": state, "stage": stage, "message": str(message),
            "error_code": str(code), "action_id": str(action_id),
            "landmark": landmark, "dock_mode": dock_mode,
            "charge_do": int(charge_do),
            "contact_push_max_mm": None if dock_mode in ("marker_charge_creep", "marker_pin_insert", "marker_two_stage", "marker_reapproach") else 0.0,
            "contact_push_distance_limit_enabled": False if dock_mode in ("marker_charge_creep", "marker_pin_insert", "marker_two_stage", "marker_reapproach") else None,
            "charging": bool(getattr(vehicle, "_charging", False)),
            "camera_aligned": bool(getattr(vehicle, "_dock_charge_camera_aligned", False)),
            "max_runtime_s": float(max_runtime_s),
            "charging_timeout_s": float(charging_timeout_s),
            "communication_timeout_s": (3.0 if current_charge_completion else 10.0) if dock_mode in ("marker_charge_creep", "marker_pin_insert", "marker_two_stage", "marker_reapproach") else None,
            "elapsed_s": round(time.monotonic() - started_mono, 3),
            "contact_elapsed_s": (round(time.monotonic() - contact_started, 3)
                                  if contact_started is not None else 0.0),
            **diagnostics,
            "arrival_check_mode": arrival_check_mode,
            "if_at_landmark": if_at_landmark,
            "if_elsewhere": if_elsewhere,
            **last_arrival,
            "started_at": started_at, "updated_at": time.time(),
        }
        if callable(report):
            report(f"dock_charge [{stage}] {message}")
        recorder = getattr(vehicle, "recorder", None)
        if recorder is not None and stage != "CONTACT_PUSH":
            try:
                recorder.record_event("dock_charge", **vehicle._dock_charge_status)
            except Exception:
                pass

    def release_contact_owner():
        if current_charge_completion:
            from .mode3_output_guard import release_mode3_output
            release_mode3_output(vehicle, action_id)

    def contact_remaining() -> float:
        if contact_started is None:
            return float(charging_timeout_s)
        return float(charging_timeout_s) - (time.monotonic() - contact_started)

    def contact_timeout() -> DockChargeError:
        detail = (f"camera_dz={diagnostics['post_charge_current_dz_mm']}mm / target={post_charge_target_dz_mm:g}mm"
                  if post_charge_target_dz_mm is not None else
                  f"seating={diagnostics['post_charge_push_commanded_mm']:.1f}/{diagnostics['post_charge_push_target_mm']:g}mm")
        return DockChargeError(
            f"CONTACT_PUSH_TIMEOUT: charging_timeout_s={float(charging_timeout_s):g}s, "
            f"elapsed={time.monotonic() - contact_started:.2f}s, "
            f"commanded={diagnostics['commanded_mm']:.1f}mm, "
            f"observed={diagnostics['observed_mm']:.1f}mm; "
            f"{detail}; 도킹/충전 최종 확인 미완료")

    async def contact_read(operation, reader):
        # Read-only retries while stationary. Never stretch the contact deadline
        # and never substitute cached IMU/DO data after a timeout.
        for attempt in range(3):
            if _is_emergency(vehicle) or bool(getattr(vehicle, "_blocked", False)):
                raise DockChargeError("CONTACT_PUSH_SAFETY_STOP: feedback 확인 중 안전 정지")
            remaining = contact_remaining()
            if remaining <= 0:
                raise contact_timeout()
            diagnostics["operation"] = operation
            try:
                return await asyncio.wait_for(reader(), timeout=min(10.0, remaining))
            except TimeoutError as exc:
                detail = f"{operation}: {exc or type(exc).__name__}"
                diagnostics["last_timeout"] = detail
                if contact_remaining() <= 0:
                    raise contact_timeout() from exc
                if attempt == 2:
                    raise DockChargeError(f"CONTACT_PUSH_FEEDBACK_TIMEOUT: {detail} (3회 조회 실패)") from exc
                diagnostics["recovery_count"] += 1
                publish("running", "CONTACT_RECOVERY", f"정지 상태에서 피드백 재조회 {attempt+1}/2 · {detail}")

    async def force_charge_off(*, failure_cleanup=False) -> None:
        if failure_cleanup and int(charge_do) == 2:
            if retain_on_motor_fault(vehicle):
                diagnostics['do2_retained_motor_0x2000'] = True
                diagnostics['dock_motor_charger_retained_motor_0x2000'] = True
                if reapproach_plan is not None:diagnostics['mode6_charger_retained_motor_0x2000'] = True
                status = getattr(vehicle, '_dock_charge_status', {}) or {}
                publish(status.get('state', 'failed'), status.get('stage', 'FAILED'),
                        str(status.get('message', ''))+' · 모터 0x2000 · DO2 OFF 생략(기존 상태 유지)',
                        code=status.get('error_code', 'DOCK_CHARGE_FAILED'))
                return
        # Always send the physical OFF write.  A manager's cached DO=False
        # cannot prove that a previous hardware ON request did not take effect
        # before raising a transport timeout.
        record_off = getattr(manager, 'record_charge_off', None)
        if callable(record_off):
            status = getattr(vehicle, '_dock_charge_status', {}) or {}
            record_off('DOCK_CHARGE_' + str(status.get('error_code') or status.get('stage') or 'PRECHECK'),
                       str(status.get('message') or '도킹 충전 출력 초기화'))
        await vehicle.io.set_do(int(charge_do), False)
        if (manager is not None
                and int(getattr(getattr(manager, "config", None), "charge_do", charge_do)) == int(charge_do)):
            manager._charge_do_state = False

    vehicle._dock_charge_camera_aligned = False
    publish("running", "PRECHECK", "도킹 안전 상태 확인 중")
    from .dock_motor_charger_hold import arm_session,note_do2_on,retain_on_motor_fault,cancel as cancel_motor_charge_hold
    arm_session(vehicle,action_id,motor_fault_token)
    try:
        begin_session = getattr(manager, 'begin_camera_dock_session', None)
        if dock_mode in ("marker_charge_creep", "marker_pin_insert", "marker_two_stage", "marker_reapproach") and callable(begin_session):
            begin_session()
        # Never retain a previously asserted charge relay during a new physical move.
        await force_charge_off()
        setter = getattr(manager, "_set_do", None)
        station = str(getattr(vehicle, "_station", "") or "").strip()
        if camera_only:
            at_landmark, match_source, pose_error = True, "camera_only", None
        else:
            if heading_plan is not None:
                from .heading_docking import entry_match
                at_landmark,match_source,pose_error=entry_match(vehicle,landmark,float(arrival_tolerance_mm))
                if match_source=='VDA_POSITION_UNAVAILABLE':
                    raise DockChargeError('MODE7_VDA_POSITION_UNAVAILABLE: 7번 시작 전 VDA 위치 확인 필요')
            else:
                at_landmark, match_source, pose_error = _landmark_arrival(
                    vehicle, landmark, arrival_check_mode,
                    float(arrival_tolerance_mm), float(arrival_angle_deg))
        last_arrival.update({
            "current_station": station or "unknown", "at_landmark": bool(at_landmark),
            "source": match_source,
            "pose_error_mm": round(pose_error[0], 2) if pose_error else None,
            "pose_angle_error_deg": round(pose_error[1], 3) if pose_error else None,
        })
        need_navigation = False if camera_only else ((if_at_landmark == "navigate") if at_landmark else (if_elsewhere == "navigate"))
        last_arrival["branch"] = "NAVIGATE" if need_navigation else "DOCK" if at_landmark else "FAIL"
        publish("running", "POSITION_CHECK", f"현재 위치 {station or 'unknown'} · {landmark} "
                f"일치={at_landmark} ({match_source}), 분기={last_arrival['branch']}")
        if not camera_only and not at_landmark and not need_navigation:
            raise DockChargeError(f"NOT_AT_LANDMARK: 현재 {station or 'unknown'} · 목표 {landmark} · "
                                  f"이동하지 않도록 블록에 설정되어 중단")
        if need_navigation:
            publish("running", "NAVIGATION", f"{station or 'unknown'} → {landmark} 이동 중")
            navigating = True
            await vehicle.navigation.goto_station(landmark)
            result = await vehicle.wait_navigation_terminal(expected_station=landmark, cancel_on_timeout=True)
            navigating = False
            arrived = str(getattr(vehicle, "_station", "") or "").strip()
            controller_target = str(result.get("target_id", "") or "").strip() if isinstance(result, dict) else ""
            task_status = result.get("task_status") if isinstance(result, dict) else None
            if arrival_check_mode == 'vda':
                # Navigation completion and VDA state publication can be one
                # frame apart. Never accept a stale controller station here.
                deadline = asyncio.get_running_loop().time() + 5.0
                while True:
                    if _is_emergency(vehicle) or bool(getattr(vehicle, '_blocked', False)):
                        raise DockChargeError('VDA_ARRIVAL_SAFETY_STOP: LM 도착 확인 중 안전 정지')
                    try:
                        if heading_plan is not None:
                            from .heading_docking import entry_match
                            vda_arrived,match_source,pose_error=entry_match(vehicle,landmark,float(arrival_tolerance_mm))
                        else:
                            vda_arrived, match_source, pose_error = _landmark_arrival(
                                vehicle, landmark, 'vda', float(arrival_tolerance_mm), float(arrival_angle_deg))
                    except DockChargeError:
                        vda_arrived = False
                    if vda_arrived:
                        break
                    if asyncio.get_running_loop().time() >= deadline:
                        raise DockChargeError(f'VDA_LANDMARK_NOT_CONFIRMED: {landmark} VDA 도착 미확인')
                    await asyncio.sleep(.1)
                last_arrival['source'] = match_source
            elif arrived != landmark and not (not arrived and controller_target == landmark and task_status == 4):
                raise DockChargeError(f"LM arrival not confirmed: expected {landmark}, got {arrived or controller_target or 'unknown'}")
            # Landmark arrival is required but not sufficient: DO2 will be
            # requested just before the camera runner, and only a camera DOCKED
            # result followed by charging=true completes this action.
            last_arrival.update({"current_station": arrived or controller_target or "unknown", "at_landmark": True})
        elif camera_only:
            publish("running", "NAVIGATION", "카메라 화면에서 직접 실행 · 랜드마크 이동 생략")
        else:
            publish("running", "NAVIGATION", f"이미 {landmark}에 있어 이동 생략 ({match_source})")

        if _is_emergency(vehicle):
            raise DockChargeError("emergency stop before camera docking")
        if bool(getattr(vehicle, "_blocked", False)):
            raise DockChargeError("controller reports blocked before camera docking")
        if current_charge_completion or heading_plan is not None:
            vehicle._mode3_camera_motion_owned = True
            def handoff_guard():
                if (_is_emergency(vehicle) or bool(getattr(vehicle, '_blocked', False))
                        or bool(getattr(vehicle, '_mode3_output_stop_requested', False))
                        or bool(getattr(manager, '_external_departure_override', False))
                        or not bool(getattr(vehicle, '_dock_charge_in_progress', False))):
                    raise DockChargeError('MODE3_CAMERA_HANDOFF_SAFETY_STOP: 카메라 전환 중 안전/출발 상태 변경')
            from .mode3_handoff import prepare_mode3_camera_handoff
            diagnostics['operation'] = 'CAMERA_HANDOFF/API2000+3003+1005'
            publish('running', 'CAMERA_HANDOFF', 'LM 접근 완료 · 기존 이동 정리 · AMR 실정지 확인 후 카메라 도킹 시작')
            handoff = await prepare_mode3_camera_handoff(vehicle,
                navigation_used=need_navigation, guard=handoff_guard)
            diagnostics['camera_handoff_standstill_verified'] = handoff['standstill_verified']
            diagnostics['camera_handoff_navigation_cleared'] = handoff['navigation_cleared']
        if heading_plan is not None:
            from .heading_docking import align
            diagnostics['operation']='MODE7_MAP_HEADING/API1004+2010'
            await align(vehicle,plan=heading_plan,remaining=lambda:float(max_runtime_s)-(time.monotonic()-started_mono),
                guard=handoff_guard,diagnostics=diagnostics,publish=publish,
                landmark=landmark,position_tolerance_mm=float(arrival_tolerance_mm))
        if dock_mode=='marker_charge_creep' and current_charge_completion:
            if before_charge_enable is not None:
                await before_charge_enable()
                before_charge_enable=None  # Do not switch the prepared charger to AUTO again at PASS.
            from .mode3_early_charger import start_before_camera
            diagnostics['operation']='CHARGER_EARLY_START/API1001'
            publish('running','CHARGER_EARLY_START','3번 카메라 정렬 시작 전 · DO2는 기존 상태 유지 · 충전기 MANUAL/START 준비')
            await start_before_camera(vehicle,action_id=action_id,
                remaining=lambda:float(max_runtime_s)-(time.monotonic()-started_mono),
                diagnostics=diagnostics,publish=publish)
            manual_charger_started=True
        if dock_runner is None:
            from .docking_action import default_config_path, run_camera_docking
            dock_runner = run_camera_docking
            config_path = default_config_path()
        else:
            config_path = None
        # Modes 1 and 2 retain their original pre-camera DO-on timing.
        # Mode 3 keeps the output OFF during visual alignment and explicitly
        # arms/verifies DO2 AFTER PASS, immediately before the contact push.
        vehicle._dock_charge_camera_aligned = False
        baseline_seq = int(getattr(vehicle, "_charging_status_seq", 0) or 0)
        if dock_mode not in ("marker_charge_creep", "marker_pin_insert", "marker_two_stage", "marker_reapproach"):
            publish("running", "DO_ON", f"LM 접근 확인 · DO{int(charge_do)} ON 요청 (카메라 도킹 전)")
            setter = getattr(manager, "_set_do", None)
            if int(charge_do)==2:note_do2_on(vehicle)
            charge_on = True  # write may have succeeded even if RPC times out
            if callable(setter) and int(getattr(getattr(manager, "config", None), "charge_do", charge_do)) == int(charge_do):
                await setter(int(charge_do), True)
            else:
                await vehicle.io.set_do(int(charge_do), True)
            publish("running", "CAMERA_DOCKING", f"DO{int(charge_do)} ON · 카메라 도킹 ({dock_mode}) 진행 중")
        else:
            publish("running", "CAMERA_DOCKING", "3번 카메라 정렬 중 · DO2 OFF 유지 (PASS 뒤에 ON)")
        kwargs = dict(live=True, action_id=action_id, max_runtime_s=float(max_runtime_s),
                      dock_mode="marker" if dock_mode in ("marker_charge_creep", "marker_pin_insert", "marker_two_stage", "marker_reapproach") else dock_mode)
        if dock_mode in ("marker_charge_creep", "marker_pin_insert", "marker_two_stage", "marker_reapproach"):
            kwargs["marker_target_mode"] = dock_mode
        if config_path is not None:
            kwargs['config_path'] = config_path
        if two_stage_plan is not None:
            kwargs["two_stage_plan"] = two_stage_plan
        if reapproach_plan is not None:
            from .reapproach_docking import return_to_entry, PHASE as trigger_phase
            def mode6_remaining():
                return float(max_runtime_s) - (time.monotonic() - started_mono)
            def mode6_guard():
                handoff_guard()
                if mode6_remaining() <= 0:
                    raise DockChargeError("MODE6_TIMEOUT: 접근/복귀/재도킹 전체 제한시간 도달")
            kwargs.update(reapproach_plan=reapproach_plan, reapproach_probe=True, max_runtime_s=max(.001, mode6_remaining()))
            probe = await asyncio.wait_for(dock_runner(vehicle, **kwargs), timeout=max(.001, mode6_remaining()))
            if not getattr(probe, "success", False) or getattr(probe, "phase", "") != trigger_phase:
                raise DockChargeError(f"MODE6_TRIGGER_APPROACH_FAILED: {getattr(probe, 'message', '복귀 기준 접근 실패')}")
            await return_to_entry(vehicle, landmark=landmark, remaining=mode6_remaining,
                guard=mode6_guard, diagnostics=diagnostics, publish=publish,
                arrival_check_mode="vda", arrival_tolerance_mm=arrival_tolerance_mm, arrival_angle_deg=arrival_angle_deg)
            vehicle._mode6_return_verified_action = str(action_id)
            if before_charge_enable is not None:
                await before_charge_enable()
                before_charge_enable=None
            from .mode6_motor_charger_hold import arm as arm_mode6_charger_hold
            from .mode6_entry_charge import prepare as prepare_mode6_power
            arm_mode6_charger_hold(vehicle,action_id,motor_fault_token)
            charge_on=True
            diagnostics['operation']='MODE6_ENTRY_POWER/API6001+1001'
            await prepare_mode6_power(vehicle,action_id=action_id,remaining=mode6_remaining,
                diagnostics=diagnostics,publish=publish)
            manual_charger_started=True
            kwargs.update(reapproach_probe=False, max_runtime_s=max(.001, mode6_remaining()))
            outcome = await asyncio.wait_for(dock_runner(vehicle, **kwargs), timeout=max(.001, mode6_remaining()))
        else:
            outcome = await dock_runner(vehicle, **kwargs)
        if not bool(getattr(outcome, "success", False)):
            phase = str(getattr(outcome, "phase", "FAILED"))
            message = str(getattr(outcome, "message", "camera docking did not complete"))
            raise DockChargeError(f"camera docking failed ({phase}): {message}")
        if _is_emergency(vehicle) or bool(getattr(vehicle, "_blocked", False)):
            raise DockChargeError("controller safety state changed after camera docking")
        # Only completed camera docking may arm DO5 CP-map proof, even if
        # charging=true was already reported during the last millimetres.
        vehicle._dock_charge_camera_aligned = True  # First PASS permits guarded DO2/charger setup.
        if two_stage_plan is not None:
            vehicle._mode5_stage1_action = str(action_id)
            diagnostics["two_stage_entry_aligned"] = True
        publish("running", "CAMERA_DOCKED", "카메라 도킹 완료 · 마커 정렬 PASS · 충전 확인은 별도 진행")
        if dock_mode in ("marker_charge_creep", "marker_pin_insert", "marker_two_stage", "marker_reapproach"):
            from .marker_charge_observer import stop_mode3_dz_observer
            await stop_mode3_dz_observer(vehicle)
            if before_charge_enable is not None:
                publish('running', 'CHARGER_AUTO_CHECK', '카메라 PASS · 충전기 AUTO 실상태 재확인 후 DO2 ON')
                await before_charge_enable()
            if int(charge_do) != 2:
                raise DockChargeError("CONTACT_PUSH_DO2_REQUIRED: 3번 도킹은 DO2 출력만 사용")
            # Do NOT trust AutoCharge's cached _charge_do_state here: another
            # controller policy may have de-energized the physical output.
            # Send a real DO2 ON command after PASS, then demand fresh API1013
            # readback before moving. Missing/invalid feedback is a safe stop.
            publish("running", "CONTACT_DO_ON", "카메라 도킹 PASS · 전진 전 DO2 ON 명령 및 실출력 확인")
            if current_charge_completion:
                from .mode3_output_guard import arm_mode3_output
                arm_mode3_output(vehicle, action_id)
            baseline_seq = int(getattr(vehicle, "_charging_status_seq", 0) or 0)
            note_do2_on(vehicle)
            charge_on = True
            if reapproach_plan is not None and not getattr(vehicle,'_mode6_motor_charger_hold',None):
                from .mode6_motor_charger_hold import arm
                arm(vehicle,action_id,motor_fault_token)
            diagnostics["operation"] = "DO2_ON/API6001"
            try:
                if not current_charge_completion:
                    await vehicle.io.set_do(2, True)
            except TimeoutError as exc:
                # A lost write ACK is not proof the relay stayed OFF. Demand
                # actual readback below; no forward command is sent meanwhile.
                diagnostics["last_timeout"] = f"DO2 ON ACK: {exc or type(exc).__name__}"
                publish("running", "CONTACT_RECOVERY", "DO2 ON 응답 지연 · 실제 출력 재조회 후 판정")
            query_io = getattr(vehicle.io, "query", None)
            if not callable(query_io):
                raise DockChargeError("CONTACT_PUSH_DO_FEEDBACK_UNAVAILABLE: DO2 출력 조회 불가 · 전진 금지")

            async def check_charge_output() -> bool:
                try:
                    io_status = await contact_read("DO2_FEEDBACK/API1013", query_io)
                except DockChargeError:
                    raise
                except Exception as exc:
                    raise DockChargeError(f"CONTACT_PUSH_DO_FEEDBACK_FAILED: {type(exc).__name__}: {exc}") from exc
                if not isinstance(io_status, dict):
                    raise DockChargeError("CONTACT_PUSH_DO_FEEDBACK_UNAVAILABLE: DO2 상태 형식 오류")
                if io_status.get("ret_code", 0) not in (0, None):
                    raise DockChargeError(f"CONTACT_PUSH_DO_FEEDBACK_FAILED: ret_code={io_status['ret_code']}")
                outputs = io_status.get("DO", io_status.get("do"))
                if not isinstance(outputs, list):
                    raise DockChargeError("CONTACT_PUSH_DO_FEEDBACK_UNAVAILABLE: API1013 DO 목록 없음")
                for i, output in enumerate(outputs):
                    if isinstance(output, dict):
                        try:
                            if int(output.get("id", i)) != 2:
                                continue
                        except (ValueError, TypeError):
                            continue
                        if "valid" in output and not bool(output["valid"]):
                            raise DockChargeError("CONTACT_PUSH_DO_FEEDBACK_UNAVAILABLE: DO2 상태 invalid")
                        return output.get("status") in (True, 1, "true", "True", "1")
                    if i == 2:
                        return output in (True, 1, "true", "True", "1")
                raise DockChargeError("CONTACT_PUSH_DO_FEEDBACK_UNAVAILABLE: DO2 채널 없음")

            # Relay changes can take a moment to appear in controller feedback.
            # Finite camera ΔZ uses bounded ON repair; explicit legacy SDK
            # callers retain their original initial confirmation policy.
            do_confirmed = False
            if current_charge_completion:
                from .continuous_contact import ensure_mode3_do2_on
                do_confirmed = await ensure_mode3_do2_on(vehicle, check_charge_output,
                    contact_remaining, diagnostics, publish)
            else:
                for attempt in range(3):
                    if _is_emergency(vehicle) or bool(getattr(vehicle, "_blocked", False)):
                        raise DockChargeError("CONTACT_PUSH_SAFETY_STOP: DO2 확인 중 안전 정지")
                    if await check_charge_output():
                        do_confirmed = True
                        break
                    if attempt != 2:
                        await asyncio.sleep(0.15)
                        await vehicle.io.set_do(2, True)
            if not do_confirmed:
                raise DockChargeError("CONTACT_PUSH_DO2_OFF: DO2 ON 미확인 · 전진 금지")
            if manager is not None and int(getattr(getattr(manager, "config", None), "charge_do", 2)) == 2:
                manager._charge_do_state = True
            publish("running", "CONTACT_DO_READY", "DO2 ON 실출력 확인 · 충전기 수동 충전 시작 준비")
            from .mode3_charger import start_manual_contact_charger
            diagnostics["operation"] = "CHARGER_MANUAL_START/API1001"
            publish("running", "CHARGER_MANUAL_START", "DO2 ON · 충전기 MANUAL 실상태 확인 → 충전 시작 요청")
            async def confirm_or_rearm_do2():
                return await ensure_mode3_do2_on(vehicle, check_charge_output,
                    contact_remaining, diagnostics, publish)
            manual_result = await start_manual_contact_charger(vehicle,
                confirm_do2=confirm_or_rearm_do2 if current_charge_completion else check_charge_output,
                verify_start=current_charge_completion, remaining=contact_remaining,
                diagnostics=diagnostics, publish=publish)
            manual_charger_started = True
            diagnostics["charger_manual_mode_verified"] = bool(manual_result.get("manual_mode_verified"))
            diagnostics["charger_start_acknowledged"] = bool(manual_result.get("start_acknowledged"))
            diagnostics['charger_start_verified'] = bool(manual_result.get('start_verified'))
            start_ok = diagnostics['charger_start_verified'] if current_charge_completion else diagnostics['charger_start_acknowledged']
            if not diagnostics["charger_manual_mode_verified"] or not start_ok:
                raise DockChargeError("MODE3_CHARGER_START_UNVERIFIED: MANUAL/START 확인 실패 · 전진 금지")
            baseline_seq = int(manual_result.get("charging_baseline_seq", baseline_seq))
            publish("running", "CHARGER_MANUAL_READY", "충전기 MANUAL 확인 · START 수락 · IMU 직진 시작 준비")
            contact_started = time.monotonic()
            if post_charge_target_dz_mm is not None and two_stage_plan is None and reapproach_plan is None:
                from .marker_charge_observer import start_mode3_dz_observer
                start_mode3_dz_observer(vehicle, action_id=action_id, config_path=config_path, marker_target_mode=dock_mode)
                camera_dz_observer_started = True
        if two_stage_plan is not None:
            from .two_stage_docking import run_final_stage
            diagnostics["operation"] = "CAMERA_STAGE2/API2010"
            await run_final_stage(vehicle, runner=dock_runner, kwargs=kwargs, plan=two_stage_plan,
                remaining=contact_remaining, check_do2=confirm_or_rearm_do2,
                diagnostics=diagnostics, publish=publish)
            diagnostics["post_charge_push_completed"] = True
            await confirm_or_rearm_do2()
            publish("running", "CAMERA_STAGE2_DOCKED", "5번 2차 정답 ΔX/ΔZ/각도 PASS · 추가 전진 없음 · 정지/충전 최종 확인")
        if reapproach_plan is not None:
            diagnostics.update(reapproach_phase="WAIT_CHARGING", post_charge_push_completed=True)
        if (two_stage_plan is not None or reapproach_plan is not None) and on_camera_aligned is None and config_path is not None:
            from .marker_charge_observer import start_mode3_dz_observer
            start_mode3_dz_observer(vehicle, action_id=action_id, config_path=config_path,
                marker_target_mode="marker_two_stage_final" if two_stage_plan is not None else "marker_reapproach")
            camera_dz_observer_started = True
        if dock_mode in ("marker_charge_creep", "marker_pin_insert", "marker_two_stage", "marker_reapproach") and on_camera_aligned is not None:
            # The LIVE camera source has now been closed by dock_runner finally.
            # An observer can re-open it without issuing any motion commands.
            on_camera_aligned()
        if manager is not None:
            manager._manual_dock_charge_signal_armed = True
            manager.start()  # DO5 watcher even if SOC Auto Charge is off
            await manager._update_docked_signal(
                at_cp=manager._at_charge_cp(),
                task_status=manager._task_status(),
                charging=bool(getattr(vehicle, "_charging", False)),
            )
        if dock_mode in ("marker_charge_creep", "marker_pin_insert"):
            # Keep one IMU-corrected velocity stream from DO2 ON to the optical
            # endpoint. Charging is diagnostic here, never a motion gate. Only
            # explicit SDK target=None callers retain the legacy pulse path.
            from .docking_action import _safe_stop
            motion = (getattr(vehicle, "move_straight_imu_mm", None)
                      if post_charge_target_dz_mm is None else
                      getattr(getattr(vehicle, "control", None), "drive_native", None))
            if not callable(motion) or not callable(getattr(vehicle, "read_imu_heading_rad", None)):
                raise DockChargeError("CONTACT_PUSH_IMU_UNAVAILABLE: mode 3 requires API1014 heading feedback")

            def fresh_charging() -> bool:
                if not bool(getattr(vehicle, "_charging", False)):
                    return False
                seq = getattr(vehicle, "_charging_status_seq", None)
                return seq is None or int(seq) > baseline_seq

            travelled_mm = 0.0  # commanded displacement, NOT encoder-derived position
            seating_mm = 0.0  # fresh signed forward displacement, NOT requested distance
            seating_commanded_mm = 0.0
            seating_origin = None
            seating_previous_pose = None
            # Bound unsuccessful corrective pulses independently of the old
            # pre-contact STALL policy. Never push indefinitely on frozen pose.
            seating_command_budget_mm = max(10.0, post_charge_push_distance_mm * 5.0)

            def latch_charging_contact() -> bool:
                if not diagnostics["charging_contact_seen"]:
                    true_seq = int(getattr(vehicle, "_charging_last_true_seq", 0) or 0)
                    if fresh_charging() or true_seq > baseline_seq:
                        diagnostics["charging_contact_seen"] = True
                        publish("running", "CONTACT_SEATING",
                                (f"첫 charging 신호 감지 · DO2 ON 유지 · 목표 ΔZ {post_charge_target_dz_mm:g}mm까지 전진"
                                 if post_charge_target_dz_mm is not None else
                                 f"첫 charging 신호 감지 · DO2 ON 유지 · {post_charge_push_distance_mm:g}mm 추가 전진 설정"))
                return diagnostics["charging_contact_seen"]

            def seer_xy_m():
                try:
                    mx = float(getattr(vehicle, "_x"))
                    my = float(getattr(vehicle, "_y"))
                    to_native = getattr(vehicle, "position_to_native", None)
                    if callable(to_native):
                        mx, my = float(to_native(mx)), float(to_native(my))
                    if math.isfinite(mx) and math.isfinite(my):
                        return (mx, my)
                except (TypeError, ValueError, AttributeError):
                    pass
                return None
            start_pose = seer_xy_m()
            # Pre-contact searching retains the user's no-STALL policy.
            # Post-contact seating separately requires fresh API1004 movement.
            if start_pose is None and post_charge_target_dz_mm is None:
                raise DockChargeError("CONTACT_PUSH_ODOM_UNAVAILABLE: measured XY pose required")

            async def update_seating_measurement():
                nonlocal seating_mm, seating_origin, seating_previous_pose
                reader = getattr(getattr(vehicle, 'status_service', None), 'get_location', None)
                if not callable(reader):
                    reader = getattr(vehicle, 'get_localization_info', None)
                if not callable(reader):
                    raise DockChargeError('CONTACT_PUSH_SEATING_POSE_UNAVAILABLE: 실측 API1004 위치 조회 불가')
                response = await contact_read('SEATING_POSE/API1004', reader)
                if not isinstance(response, dict) or response.get('ret_code', 0) not in (0, None):
                    raise DockChargeError('CONTACT_PUSH_SEATING_POSE_UNAVAILABLE: API1004 응답 오류')
                try:
                    pose = tuple(float(response[key]) for key in ('x', 'y', 'angle'))
                except (KeyError, TypeError, ValueError, OverflowError) as exc:
                    raise DockChargeError('CONTACT_PUSH_SEATING_POSE_UNAVAILABLE: API1004 x/y/angle 누락') from exc
                if not all(math.isfinite(v) for v in pose):
                    raise DockChargeError('CONTACT_PUSH_SEATING_POSE_UNAVAILABLE: 유효하지 않은 위치')
                if _is_emergency(vehicle) or bool(getattr(vehicle, '_blocked', False)):
                    raise DockChargeError('CONTACT_PUSH_SAFETY_STOP: 실측 전진 확인 중 안전 정지')
                if seating_origin is None:
                    seating_origin = pose
                dx, dy = pose[0] - seating_origin[0], pose[1] - seating_origin[1]
                heading = seating_origin[2]  # Map heading; IMU north need not match it.
                forward = (dx * math.cos(heading) + dy * math.sin(heading)) * 1000.
                lateral = (-dx * math.sin(heading) + dy * math.cos(heading)) * 1000.
                angle_error = abs((pose[2] - heading + math.pi) % (2 * math.pi) - math.pi)
                jump_mm = (math.hypot(pose[0] - seating_previous_pose[0], pose[1] - seating_previous_pose[1]) * 1000.
                           if seating_previous_pose is not None else 0.)
                if abs(lateral) > 2. or forward < -2. or angle_error > math.radians(2.) or jump_mm > 3.:
                    raise DockChargeError(f'CONTACT_PUSH_SEATING_POSE_INVALID: 전진={forward:.3f}mm '
                                          f'횡방향={lateral:.3f}mm 위치변화={jump_mm:.3f}mm')
                seating_previous_pose = pose
                seating_mm = max(0., forward)
                diagnostics['post_charge_push_measured_mm'] = seating_mm
                diagnostics['post_charge_push_lateral_mm'] = lateral
                diagnostics['post_charge_push_baseline_native'] = list(seating_origin)
                diagnostics['observed_mm'] = math.hypot(pose[0] - start_pose[0], pose[1] - start_pose[1]) * 1000.

            async def seating_complete():
                if not diagnostics['charging_contact_seen']:
                    return False
                if post_charge_push_distance_mm > 0.:
                    if seating_origin is None:
                        await update_seating_measurement()
                    if seating_mm < post_charge_push_distance_mm - 1e-6:
                        return False
                    # Re-read while stopped, so a single transient pose cannot
                    # substitute for completed physical displacement.
                    await update_seating_measurement()
                    if seating_mm < post_charge_push_distance_mm - 1e-6:
                        return False
                if not await check_charge_output():
                    raise DockChargeError('CONTACT_PUSH_DO2_OFF: 실측 추가 전진 완료 확인 중 DO2 OFF')
                if _is_emergency(vehicle) or bool(getattr(vehicle, '_blocked', False)):
                    raise DockChargeError('CONTACT_PUSH_SAFETY_STOP: 실측 추가 전진 완료 확인 중 안전 정지')
                return True
            try:
                reference_read = contact_read("IMU_REFERENCE/API1014", vehicle.read_imu_heading_rad)
                reference_heading = float(await asyncio.wait_for(reference_read,
                    timeout=max(.001, min(3., contact_remaining()))) if current_charge_completion
                    else await reference_read)
                if not math.isfinite(reference_heading):
                    raise ValueError("nonfinite heading")
            except DockChargeError:
                raise
            except Exception as exc:
                raise DockChargeError(f"CONTACT_PUSH_IMU_UNAVAILABLE: {exc}") from exc
            motion_text = (f"{post_charge_push_speed_mps * 1000:g}mm/s 연속 전진 · 목표 ΔZ {post_charge_target_dz_mm:g}mm · charging 값과 무관하게 목표에서 정지"
                           if post_charge_target_dz_mm is not None else "20mm/s 펄스 전진")
            publish("running", "CONTACT_PUSH", f"카메라 도킹 완료 · DO2 ON 확인 · IMU 헤딩 유지 · {motion_text} · 충전 제한 {float(charging_timeout_s):g}초")
            stop_problem = None
            motion_recoveries = 0
            try:
                while True:
                    if post_charge_target_dz_mm is not None:
                        from .continuous_contact import run_continuous_contact
                        from .mode3_charger_keeper import ensure_contact_charger_started
                        async def check_contact_charger():
                            return await ensure_contact_charger_started(vehicle,
                                remaining=contact_remaining, diagnostics=diagnostics, publish=publish)
                        result = await run_continuous_contact(
                            vehicle, action_id=action_id, baseline_seq=baseline_seq,
                            target_dz_mm=post_charge_target_dz_mm,
                            speed_mps=post_charge_push_speed_mps,
                            reference_yaw_rad=reference_heading,
                            remaining=contact_remaining, check_do2=check_charge_output,
                            diagnostics=diagnostics, publish=publish,
                            timeout_error=contact_timeout, check_charger=check_contact_charger,
                            **({"align_to_marker": True} if dock_mode == "marker_pin_insert" else {}))
                        diagnostics["post_charge_current_dz_mm"] = result["dz_mm"]
                        diagnostics["post_charge_push_completed"] = True
                        break
                    if _is_emergency(vehicle) or bool(getattr(vehicle, "_blocked", False)):
                        raise DockChargeError("CONTACT_PUSH_SAFETY_STOP: SEER emergency/BLOCKED")
                    latch_charging_contact()
                    if await seating_complete():
                        diagnostics["post_charge_push_completed"] = True
                        break
                    if contact_remaining() <= 0:
                        raise contact_timeout()
                    # Check DO2 again during longer approaches. If it drops,
                    # abort the push rather than driving with the charger OFF.
                    if (diagnostics["charging_contact_seen"] or int(round(travelled_mm * 2)) % 10 == 0) and not await check_charge_output():
                        raise DockChargeError("CONTACT_PUSH_DO2_OFF: 전진 중 DO2 OFF 감지 · 정지")
                    latch_charging_contact()
                    if contact_remaining() <= 0:
                        raise contact_timeout()
                    if _is_emergency(vehicle) or bool(getattr(vehicle, "_blocked", False)):
                        raise DockChargeError("CONTACT_PUSH_SAFETY_STOP: 전진 직전 안전 정지")
                    seating_step = diagnostics["charging_contact_seen"]
                    # Charging may arrive during the DO read above. A zero
                    # target must stop here as well, without a zero-length move.
                    if await seating_complete():
                        diagnostics["post_charge_push_completed"] = True
                        break
                    step_mm = min(post_charge_push_speed_mps * 100., post_charge_push_distance_mm - seating_mm) if seating_step else 0.5
                    if seating_step and seating_commanded_mm + step_mm > seating_command_budget_mm + 1e-6:
                        raise DockChargeError('CONTACT_PUSH_SEATING_UNCONFIRMED: '
                            f'설정 {post_charge_push_distance_mm:g}mm / 실측 {seating_mm:.3f}mm / '
                            f'명령 {seating_commanded_mm:.3f}mm · 실제 이동 미확인 · 정지')
                    diagnostics["operation"] = "SEATING_STEP/API1014+2010" if seating_step else "IMU_STEP/API1014+2010"
                    move_options = {"reference_yaw_rad": reference_heading}
                    if seating_step:
                        move_options["allow_charging"] = True
                    try:
                        step_result = await asyncio.wait_for(vehicle.move_straight_imu_mm(
                            step_mm, post_charge_push_speed_mps if seating_step else 0.02, **move_options),
                            timeout=max(0.001, contact_remaining()))
                    except TimeoutError as exc:
                        # Delivery of a motion request is uncertain. Confirm a
                        # separate stop FIRST; do not replay the failed request.
                        # Include that pulse in commanded-distance diagnostics.
                        travelled_mm += step_mm
                        diagnostics["commanded_mm"] = travelled_mm
                        if seating_step:
                            seating_commanded_mm += step_mm
                            diagnostics['post_charge_push_commanded_mm'] = seating_commanded_mm
                        diagnostics["last_timeout"] = str(exc) or type(exc).__name__
                        diagnostics["operation"] = "RECOVERY_STOP/API2000"
                        stop_result = await _safe_stop(vehicle, timeout_s=10.0)
                        if "confirmed" not in stop_result or "transport failed" in stop_result:
                            raise DockChargeError(f"CONTACT_PUSH_STOP_FAILED: {stop_result}; {diagnostics['last_timeout']}") from exc
                        if _is_emergency(vehicle) or bool(getattr(vehicle, "_blocked", False)):
                            raise DockChargeError("CONTACT_PUSH_SAFETY_STOP: recovery 중 안전 정지") from exc
                        if contact_remaining() <= 0:
                            raise contact_timeout() from exc
                        # Once the configured seating move is in progress, uncertain
                        # motion delivery must not lead to a replay or a new
                        # seating origin. Read-only IMU timeouts can recover.
                        if seating_step and not str(exc).startswith("CONTACT_PUSH_IMU_TIMEOUT:"):
                            raise DockChargeError(
                                f"CONTACT_PUSH_SEATING_TIMEOUT: 추가 전진량 확인 불가 · 재전진 금지 · {diagnostics['last_timeout']}") from exc
                        latch_charging_contact()
                        if contact_remaining() <= 0:
                            raise contact_timeout() from exc
                        motion_recoveries += 1
                        if motion_recoveries > 2:
                            raise DockChargeError(f"CONTACT_PUSH_COMM_TIMEOUT: 반복 통신 타임아웃 · {diagnostics['last_timeout']}") from exc
                        diagnostics["recovery_count"] += 1
                        publish("running", "CONTACT_RECOVERY", f"통신 지연 후 정지 확인 · 복구 {motion_recoveries}/2 · {diagnostics['last_timeout']}")
                        if not await check_charge_output():
                            raise DockChargeError("CONTACT_PUSH_DO2_OFF: 복구 중 DO2 OFF")
                        yaw = float(await contact_read("IMU_RECOVERY/API1014", vehicle.read_imu_heading_rad))
                        error = (yaw-reference_heading+math.pi) % (2*math.pi)-math.pi
                        if not math.isfinite(yaw) or abs(error) > math.radians(2.0):
                            raise DockChargeError("CONTACT_PUSH_IMU_DEVIATION: 복구 중 헤딩 이탈")
                        pose = seer_xy_m()
                        if pose is None:
                            raise DockChargeError("CONTACT_PUSH_ODOM_LOST: recovery XY pose lost")
                        observed_mm = math.hypot(pose[0]-start_pose[0], pose[1]-start_pose[1])*1000.0
                        diagnostics["observed_mm"] = observed_mm
                        continue
                    # The primitive can yield without moving if charging
                    # arrived during its IMU read. Do not count a skipped
                    # pulse toward either total travel or the seating target.
                    moved_mm = float(step_result.get("distance_mm", step_mm)) if isinstance(step_result, dict) else step_mm
                    if not math.isfinite(moved_mm) or not 0.0 <= moved_mm <= step_mm + 1e-6:
                        raise DockChargeError("CONTACT_PUSH_DISTANCE_INVALID: invalid motion step result")
                    travelled_mm += moved_mm
                    if seating_step:
                        seating_commanded_mm += moved_mm
                        diagnostics["post_charge_push_commanded_mm"] = seating_commanded_mm
                        await update_seating_measurement()
                    diagnostics["commanded_mm"] = travelled_mm
                    latch_charging_contact()
                    # The pre-contact displacement ratio is diagnostic only;
                    # seating completion above uses its own fresh baseline.
                    if travelled_mm >= 8.0:
                        pose = seer_xy_m()
                        if pose is None:
                            raise DockChargeError("CONTACT_PUSH_ODOM_LOST: measured XY pose lost")
                        observed_mm = math.hypot(pose[0] - start_pose[0], pose[1] - start_pose[1]) * 1000.0
                        diagnostics["observed_mm"] = observed_mm
                    stage = "CONTACT_SEATING" if diagnostics["charging_contact_seen"] else "CONTACT_PUSH"
                    publish("running", stage,
                        (f"charging 감지 · DO2 ON · 목표 ΔZ {post_charge_target_dz_mm:g}mm 전진 준비"
                         if post_charge_target_dz_mm is not None and diagnostics['charging_contact_seen'] else
                         f"전진 명령 {travelled_mm:.1f}mm · charging={fresh_charging()} · 경과 {time.monotonic()-contact_started:.1f}/{float(charging_timeout_s):g}초"
                         if post_charge_target_dz_mm is not None else
                         f"전진 명령 {travelled_mm:.1f}mm · 첫 charging 후 실측 {seating_mm:.3f}/{post_charge_push_distance_mm:g}mm · 추가 전진 명령 {seating_commanded_mm:.3f}mm · 경과 {time.monotonic()-contact_started:.1f}/{float(charging_timeout_s):g}초 · charging={fresh_charging()}"))
            finally:
                stop_result = await _safe_stop(vehicle, timeout_s=10.0)
                if "transport failed" in stop_result:
                    stop_problem = stop_result
            if stop_problem:
                raise DockChargeError(f"CONTACT_PUSH_STOP_FAILED: {stop_problem}")
            publish("running", "CONTACT_SEATED",
                    (f"DO2 ON 전진 · 목표 ΔZ {post_charge_target_dz_mm:g}mm 도달 "
                     f"(현재 {diagnostics['post_charge_current_dz_mm']:.3f}mm) · 정지 · 충전 유지 확인"
                     if post_charge_target_dz_mm is not None else
                     f"첫 charging 후 실측 {seating_mm:.3f}mm 추가 전진 완료 · 정지 · charging 최종 확인"))
        if current_charge_completion:
            # STOP acknowledgement precedes physical deceleration. Do not arm
            # the charge keeper until fresh speed feedback confirms standstill.
            from .charge_motion import wait_robot_stopped
            def final_stop_guard():
                if (_is_emergency(vehicle) or bool(getattr(vehicle, '_blocked', False))
                        or not bool(getattr(vehicle, '_dock_charge_in_progress', False))
                        or not bool(getattr(vehicle, '_dock_charge_camera_aligned', False))
                        or bool(getattr(manager, '_external_departure_override', False))):
                    raise DockChargeError('CONTACT_PUSH_SAFETY_STOP: 최종 정지 확인 중 안전/도킹/출발 상태 변경')
                if contact_remaining() <= 0:
                    raise contact_timeout()
            diagnostics['operation'] = 'FINAL_STOP_VERIFY/API1005'
            publish('running', 'CONTACT_STOP_VERIFY', '목표 ΔZ 도달 · 전진 정지 · AMR 실속도 정지 확인')
            try:
                await wait_robot_stopped(vehicle, guard=final_stop_guard,
                    timeout_s=max(.001, min(3., contact_remaining())))
            except DockChargeError:
                raise
            except Exception as exc:
                raise DockChargeError(f'CONTACT_PUSH_STOP_UNVERIFIED: {exc}') from exc
            diagnostics['contact_final_stop_verified'] = True
            if two_stage_plan is not None:
                vehicle._mode5_stage2_pending = False
                diagnostics['two_stage_phase'] = 'WAIT_CHARGING'
            # Contact charging normally precedes the optical endpoint. Accept
            # current true without requiring another sample/edge after STOP.
            # A historical true latch is never proof when current is false.
            diagnostics['charging_status_seq_at_target_stop'] = getattr(vehicle, '_charging_status_seq', None)
        publish("running", "WAIT_CHARGING", f"DO{int(charge_do)} ON · 현재 charging=true 확인 · 이미 충전 중이면 완료"
                if current_charge_completion else
                f"DO{int(charge_do)} ON · charging=true 응답 대기 ({float(charging_timeout_s):g}초)")
        # Camera ΔZ uses current charging; other modes retain the cycle counter.
        # DO2 ON alone or an old true latch cannot substitute for current true.
        deadline = asyncio.get_running_loop().time() + max(0.0, contact_remaining())
        while True:
            if not current_charge_completion and asyncio.get_running_loop().time() >= deadline:
                break
            if _is_emergency(vehicle):
                raise DockChargeError("EMERGENCY: 충전 상태 확인 중 비상정지")
            if bool(getattr(vehicle, "_blocked", False)):
                raise DockChargeError("BLOCKED: 충전 상태 확인 중 장애물 정지")
            from .charge_feedback import charging_sample
            charging_now = charging_sample(vehicle) is True
            sequence = getattr(vehicle, "_charging_status_seq", None)
            if charging_now and (current_charge_completion or sequence is None or int(sequence) > baseline_seq):
                if current_charge_completion:
                    diagnostics['charging_contact_seen'] = True
                if manager is not None:
                    confirmed = getattr(manager, 'confirm_camera_charge', None)
                    if callable(confirmed):
                        confirmed()
                    else:
                        manager._dock_charge_verified = True
                    # DO5 is dock-position proof for external equipment, not
                    # the same thing as DO2 (charger power). Do not enable it
                    # until the robot actually reports charging=true.
                    manager._manual_dock_charge_signal_armed = True
                    await manager._update_docked_signal(
                        at_cp=manager._at_charge_cp(),
                        task_status=manager._task_status(),
                        charging=True,
                    )
                    manager.start()  # DO5-only monitor if Auto Charge disabled
                message = f"dock_charge 완료: charging=true 확인, DO{int(charge_do)} ON · DO5 도킹 상태 반영"
                record(vehicle,'DOCK_CHARGE_CONFIRMED',dict(message=message,charge_do=int(charge_do)))
                if two_stage_plan is not None:
                    diagnostics["two_stage_phase"] = "COMPLETE"
                if reapproach_plan is not None:
                    diagnostics["reapproach_phase"] = "COMPLETE"
                publish("success", "CHARGING_CONFIRMED", message)
                return message
            if asyncio.get_running_loop().time() >= deadline:
                break
            if current_charge_completion:
                await confirm_or_rearm_do2()
                from .mode3_charger_keeper import ensure_contact_charger_started
                await ensure_contact_charger_started(vehicle, remaining=contact_remaining,
                    diagnostics=diagnostics, publish=publish)
            await asyncio.sleep(min(.1, max(.001, deadline - asyncio.get_running_loop().time())))
        raise DockChargeError(f"CHARGING_TIMEOUT: DO{int(charge_do)} ON 후 {float(charging_timeout_s):g}초 이내 charging=true 미확인")
    except asyncio.CancelledError:
        cancel_motor_charge_hold(vehicle,'사용자 중지/취소')
        if recovery is not None:
            recovery.operator_stop_serial += 1
            recovery.abort_requested = True
        release_contact_owner()
        publish("cancelled", "CANCELLED", "도킹 또는 충전 확인 작업이 취소되었습니다", code="CANCELLED")
        if charge_on:
            try:
                await force_charge_off()
            except Exception as off_exc:
                publish("failed", "DO_OFF_FAILED", f"도킹 취소 후 DO{int(charge_do)} OFF 실패: {off_exc}", code="CHARGE_OUTPUT_OFF_FAILED")
        if dock_mode in ("marker_charge_creep", "marker_pin_insert", "marker_two_stage", "marker_reapproach"):
            try:
                from .docking_action import _safe_stop
                await _safe_stop(vehicle, timeout_s=10.0)
            except Exception:
                pass
        # Cancel the pending navigation request if cancellation arrived on LM approach.
        if manual_charger_started:
            try:
                from .mode3_charger import stop_manual_contact_charger
                await stop_manual_contact_charger(vehicle, timeout_s=3. if current_charge_completion else None)
            except Exception as stop_exc:
                diagnostics["charger_cleanup_error"] = str(stop_exc)
                publish("cancelled", "CANCELLED", f"도킹 취소 · 충전기 STOP 실패: {stop_exc}", code="CANCELLED")
        # The camera docking runner itself sends a final stop in its own cleanup.
        if navigating:
            try:
                await vehicle.cancel_navigation()
            except Exception:
                pass
        raise
    except Exception as exc:
        release_contact_owner()
        if dock_mode in ("marker_charge_creep", "marker_pin_insert", "marker_two_stage", "marker_reapproach"):
            try:
                from .docking_action import _safe_stop
                await _safe_stop(vehicle, timeout_s=10.0)
            except Exception:
                pass
        # An asserted relay must not remain ON after an unverified attempt.
        diagnostics["failed_stage"] = vehicle._dock_charge_status.get("stage", "")
        diagnostics["exception_type"] = type(exc).__name__
        message = str(exc) or type(exc).__name__
        upper = message.upper()
        message = (f"{message} · operation={diagnostics['operation']} · "
                   f"charging_timeout_s={float(charging_timeout_s):g}s · "
                   f"contact_elapsed={0.0 if contact_started is None else time.monotonic()-contact_started:.2f}s")
        if message.startswith(("MODE3_CHARGER_", "MODE3_CAMERA_HANDOFF_", "MODE5_", "MODE6_", "MODE7_", "MOTOR_RECOVERY_STOP")):
            code = message.split(":", 1)[0]
        elif message.startswith("CONTACT_PUSH_"):
            code = message.split(":", 1)[0]
        elif "CHARGING_TIMEOUT" in upper:
            code = "CHARGING_TIMEOUT"
        elif "CAMERA DOCKING FAILED" in upper:
            code = "CAMERA_DOCK_FAILED"
        elif "ARRIVAL NOT CONFIRMED" in upper:
            code = "LM_ARRIVAL_FAILED"
        elif "NOT_AT_LANDMARK" in upper:
            code = "NOT_AT_LANDMARK"
        elif "LANDMARK_POSE_UNAVAILABLE" in upper:
            code = "LANDMARK_POSE_UNAVAILABLE"
        elif "BLOCKED" in upper:
            code = "BLOCKED"
        elif "EMERGENCY" in upper:
            code = "EMERGENCY"
        elif "DO" in upper and "CHARGE" in upper:
            code = "CHARGE_OUTPUT_FAILED"
        else:
            code = "DOCK_CHARGE_FAILED"
        publish("failed", "FAILED", message, code=code)
        record(vehicle,'DOCK_CHARGE_FAILED',dict(reason=code,message=message,stage=diagnostics['failed_stage']))
        if retain_on_motor_fault(vehicle):
            diagnostics['dock_motor_charger_retained_motor_0x2000']=True
            if reapproach_plan is not None:diagnostics['mode6_charger_retained_motor_0x2000']=True
            diagnostics['dock_motor_charger_hold_message']='모터 0x2000 · 충전기 STOP 생략 · 복구 후 START 재확인'
            publish('failed','FAILED',message+' · 충전기 START 유지(모터 0x2000)',code=code)
        if charge_on:
            try:
                await force_charge_off(failure_cleanup=True)
            except Exception as off_exc:
                publish("failed", "FAILED", f"{message} · DO{int(charge_do)} OFF 명령 실패: {off_exc}", code="CHARGE_OUTPUT_OFF_FAILED")
        if manual_charger_started:
            try:
                from .mode3_charger import stop_manual_contact_charger
                await stop_manual_contact_charger(vehicle, timeout_s=3. if current_charge_completion else None, failure_cleanup=True)
            except Exception as stop_exc:
                diagnostics["charger_cleanup_error"] = str(stop_exc)
                publish("failed", "FAILED", f"{message} · 충전기 STOP 실패: {stop_exc}", code=code)
        raise DockChargeError(message) from exc
    finally:
        release_contact_owner()
        try:
            if camera_dz_observer_started and vehicle._dock_charge_status.get('state') != 'success':
                from .marker_charge_observer import stop_mode3_dz_observer
                try:
                    await stop_mode3_dz_observer(vehicle, action_id=action_id)
                except Exception:
                    pass
        finally:
            # Cleanup STOP must finish before another navigation can enter.
            # Keep both action and camera motion ownership until all awaits end.
            if current_charge_completion or heading_plan is not None:
                vehicle._mode3_camera_motion_owned = False
                vehicle._mode3_output_stop_requested = False
            if reapproach_plan is not None:
                vehicle._mode6_return_verified_action = ""
                if vehicle._dock_charge_status.get("state") != "success":
                    vehicle._dock_charge_camera_aligned = False
            if two_stage_plan is not None:
                vehicle._mode5_stage1_action = ""
                vehicle._mode5_stage2_pending = False
                if vehicle._dock_charge_status.get("state") != "success":
                    vehicle._dock_charge_camera_aligned = False
            vehicle._dock_charge_in_progress = False
