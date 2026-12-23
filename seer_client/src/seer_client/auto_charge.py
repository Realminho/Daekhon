"""Autonomous low-SOC charging supervisor for one SEER AMR.

The service intentionally uses the status cache already maintained by
:class:`SeerClient` and only issues motion/DO writes when a state transition
requires it.  One adapter process owns one robot, so the robot IP is inherited
from that process; operators only configure charging policy per AMR.
"""

from __future__ import annotations

import asyncio
import json
import math
import os
import time
from dataclasses import dataclass
from pathlib import Path
from collections.abc import Mapping
from typing import TYPE_CHECKING, Optional

from .charge_motion import RobotStopPending, robot_stopped, motion_detail, wait_robot_stopped
from .charge_watch_log import check_active_charge, check_start_feedback, observation, trace, observe_waiting, supervise_log_and_soc
from .mode3_output_guard import (mode3_output_owned, should_block_do2_off,
    ignored_do2_off_response, mode3_output_diagnostic)

if TYPE_CHECKING:
    from .client import SeerClient


class ChargerPreparationError(RuntimeError):
    """A charger is not confirmed AUTO yet; no automatic approach may start."""


_TRUE = frozenset({"1", "true", "yes", "on"})
_FALSE = frozenset({"0", "false", "no", "off", ""})


def _mode3_policy_deferred(vehicle) -> bool:
    return bool((mode3_output_owned(vehicle)
                 or getattr(vehicle, '_mode3_camera_motion_owned', False))
                and not getattr(vehicle, '_emergency', False)
                and not getattr(vehicle, '_blocked', False)
                and not getattr(vehicle, '_mode3_output_stop_requested', False))


def _env_bool(name: str, default: bool) -> bool:
    raw = os.getenv(name)
    if raw is None:
        return default
    value = raw.strip().lower()
    if value in _TRUE:
        return True
    if value in _FALSE:
        return False
    raise ValueError(f"{name} must be true/false")


def _env_float(name: str, default: float) -> float:
    raw = os.getenv(name)
    return default if raw is None or not raw.strip() else float(raw)


def _env_int(name: str, default: int) -> int:
    raw = os.getenv(name)
    return default if raw is None or not raw.strip() else int(raw)


@dataclass(frozen=True)
class AutoChargeConfig:
    """Validated autonomous charging settings for one AMR."""

    enabled: bool = False
    charger_auto_restore_enabled: bool = False
    charger_ip: str = ""
    sql_dock_snapshot_path: str = ""
    mode: str = "classic"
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
    post_push_enabled: bool = False
    post_push_distance_mm: float = 20.0
    post_push_speed_mps: float = 0.02

    def __post_init__(self) -> None:
        if self.charger_ip:
            import ipaddress
            try:
                ipaddress.IPv4Address(self.charger_ip)
            except ipaddress.AddressValueError as exc:
                raise ValueError("charger_ip must be a valid IPv4 address") from exc
        if self.mode not in {"classic", "dock_charge"}:
            raise ValueError("auto-charge mode must be classic or dock_charge")
        if self.dock_charge_mode not in {"classic", "marker", "marker_charge_creep", "marker_pin_insert", "marker_two_stage", "marker_reapproach", "marker_heading_align"}:
            raise ValueError("dock_charge mode must be classic or marker")
        if not math.isfinite(float(self.post_charge_push_distance_mm)) or not 0.0 <= float(self.post_charge_push_distance_mm) <= 20.0:
            raise ValueError("post_charge_push_distance_mm must be 0..20 mm")
        if not math.isfinite(float(self.post_charge_push_speed_mps)) or not 0.001 <= float(self.post_charge_push_speed_mps) <= 0.02:
            raise ValueError("post_charge_push_speed_mps must be 0.001..0.02 m/s")
        if not math.isfinite(float(self.post_charge_target_dz_mm)) or not -100.0 <= float(self.post_charge_target_dz_mm) <= 0.0:
            raise ValueError("post_charge_target_dz_mm must be -100..0 mm")
        if not str(self.dock_charge_landmark).strip() or len(self.dock_charge_landmark) > 80:
            raise ValueError("dock_charge landmark is required (1..80 characters)")
        cp = str(self.charge_cp or "").strip()
        if self.enabled and not cp:
            raise ValueError("auto-charge charge_cp must not be empty")
        if not 0.0 <= float(self.low_soc) < float(self.high_soc) <= 100.0:
            raise ValueError("auto-charge requires 0 <= low_soc < high_soc <= 100")
        for name, value in (
            ("charge_do", self.charge_do),
            ("docked_signal_do", self.docked_signal_do),
        ):
            if not 0 <= int(value) <= 255:
                raise ValueError(f"auto-charge {name} must be between 0 and 255")
        if int(self.charge_do) == int(self.docked_signal_do):
            raise ValueError("auto-charge charge_do and docked_signal_do must differ")
        if not math.isfinite(float(self.poll_interval_sec)) or float(self.poll_interval_sec) < 0.2:
            raise ValueError("auto-charge poll_interval_sec must be >= 0.2")
        if int(self.dock_confirm_count) < 1:
            raise ValueError("auto-charge dock_confirm_count must be >= 1")
        if not math.isfinite(float(self.reconnect_delay_sec)) or float(self.reconnect_delay_sec) < 0.2:
            raise ValueError("auto-charge reconnect_delay_sec must be >= 0.2")
        if not math.isfinite(float(self.terminal_status_timeout_sec)) or float(self.terminal_status_timeout_sec) < 0.0:
            raise ValueError("auto-charge terminal_status_timeout_sec must be >= 0")
        if not math.isfinite(float(self.dock_position_tolerance_mm)) or float(self.dock_position_tolerance_mm) <= 0:
            raise ValueError("auto-charge dock_position_tolerance_mm must be > 0")
        if not math.isfinite(float(self.dock_angle_tolerance_deg)) or float(self.dock_angle_tolerance_deg) <= 0:
            raise ValueError("auto-charge dock_angle_tolerance_deg must be > 0")
        if float(self.dock_release_position_tolerance_mm) < float(self.dock_position_tolerance_mm):
            raise ValueError("auto-charge dock_release_position_tolerance_mm must be >= entry tolerance")
        if float(self.dock_release_angle_tolerance_deg) < float(self.dock_angle_tolerance_deg):
            raise ValueError("auto-charge dock_release_angle_tolerance_deg must be >= entry tolerance")
        if not math.isfinite(float(self.post_push_distance_mm)) or not 1.0 <= float(self.post_push_distance_mm) <= 200.0:
            raise ValueError("auto-charge post_push_distance_mm must be 1..200 mm")
        if not math.isfinite(float(self.post_push_speed_mps)) or not 0.005 <= float(self.post_push_speed_mps) <= 0.1:
            raise ValueError("auto-charge post_push_speed_mps must be 0.005..0.1 m/s")

    @classmethod
    def from_env(cls) -> "AutoChargeConfig":
        return cls(
            enabled=_env_bool("SEER_AUTO_CHARGE_ENABLED", False),
            charger_auto_restore_enabled=_env_bool("SEER_CHARGER_AUTO_RESTORE_ENABLED", False),
            charger_ip=os.getenv("SEER_CHARGER_IP", "").strip(),
            sql_dock_snapshot_path=os.getenv("SEER_SQL_DOCK_SNAPSHOT_PATH", "").strip(),
            # Migrate operational settings to the requested camera-3 policy.
            mode="dock_charge",
            dock_charge_landmark=(os.getenv("SEER_DOCK_CHARGE_LANDMARK", "LM1") or "LM1").strip(),
            dock_charge_mode=(os.getenv("SEER_DOCK_CHARGE_DOCK_MODE", "") if os.getenv("SEER_DOCK_CHARGE_DOCK_MODE", "") in ("marker_pin_insert", "marker_two_stage", "marker_reapproach", "marker_heading_align") else "marker_charge_creep"),
            post_charge_push_distance_mm=_env_float("SEER_POST_CHARGE_PUSH_DISTANCE_MM", 2.0),
            post_charge_push_speed_mps=_env_float("SEER_POST_CHARGE_PUSH_SPEED_MPS", 0.02),
            post_charge_target_dz_mm=_env_float("SEER_POST_CHARGE_TARGET_DZ_MM", -19.5),
            charge_cp=(os.getenv("SEER_AUTO_CHARGE_CP", "CP1") or "CP1").strip(),
            low_soc=_env_float("SEER_AUTO_CHARGE_LOW_SOC", 70.0),
            high_soc=_env_float("SEER_AUTO_CHARGE_HIGH_SOC", 80.0),
            charge_do=2,
            docked_signal_do=_env_int("SEER_AUTO_CHARGE_DOCKED_SIGNAL_DO", 5),
            poll_interval_sec=_env_float("SEER_AUTO_CHARGE_POLL_INTERVAL_SEC", 0.5),
            dock_confirm_count=_env_int("SEER_AUTO_CHARGE_DOCK_CONFIRM_COUNT", 3),
            reconnect_delay_sec=_env_float("SEER_AUTO_CHARGE_RECONNECT_DELAY_SEC", 3.0),
            terminal_status_timeout_sec=_env_float("SEER_AUTO_CHARGE_TERMINAL_STATUS_TIMEOUT_SEC", 3.0),
            dock_position_tolerance_mm=_env_float("SEER_AUTO_CHARGE_DOCK_POSITION_TOLERANCE_MM", 3.0),
            dock_angle_tolerance_deg=_env_float("SEER_AUTO_CHARGE_DOCK_ANGLE_TOLERANCE_DEG", 0.3),
            dock_release_position_tolerance_mm=_env_float("SEER_AUTO_CHARGE_DOCK_RELEASE_POSITION_TOLERANCE_MM", 15.0),
            dock_release_angle_tolerance_deg=_env_float("SEER_AUTO_CHARGE_DOCK_RELEASE_ANGLE_TOLERANCE_DEG", 1.0),
            post_push_enabled=_env_bool("SEER_AUTO_CHARGE_POST_PUSH_ENABLED", False),
            post_push_distance_mm=_env_float("SEER_AUTO_CHARGE_POST_PUSH_DISTANCE_MM", 20.0),
            post_push_speed_mps=_env_float("SEER_AUTO_CHARGE_POST_PUSH_SPEED_MPS", 0.02),
        )


class SeerAutoChargeService:
    """Continuously apply one robot's autonomous charging policy.

    Policy implemented for the user's requested CP charging flow:

    * A new automatic charge cycle starts only when Battery < low_soc.
      Battery == low_soc or any value in [low_soc, high_soc) must not start a
      new automatic move to the charge CP.
    * A CP navigation command (including a retry) may be issued only while
      Battery < low_soc.  If SOC rises into [low_soc, high_soc) before a CP
      move starts, or after a failed/canceled move, no new CP command is sent.
    * An automatic CP move that is already in flight is allowed to finish even
      if SOC rises into the Low..High band.  Once docked, charging may continue
      until Battery >= high_soc.
    * While an active automatic cycle is at charge_cp, charge_do is enabled as
      needed; Battery >= high_soc stops the automatic cycle and charge output.
    * docked_signal_do means "robot is stably docked at charge_cp", not
      "charging current is flowing".  It turns ON only after the CP plus a
      controller CP identity is observed for N consecutive polls, stays ON
      after high_soc is reached, and turns OFF only when departure is confirmed.
    """

    IDLE_TASK_STATES = frozenset({0, 4})
    ACTIVE_TASK_STATES = frozenset({1, 2, 3})
    TERMINAL_ERROR_STATES = frozenset({5, 6})

    def __init__(self, client: "SeerClient", config: AutoChargeConfig) -> None:
        self.client = client
        self.config = config
        self._task: Optional[asyncio.Task] = None
        self._running = False
        self._dock_confirm_seen = 0
        self._dock_signal_state: Optional[bool] = None
        self._charge_do_state: Optional[bool] = None
        self._cp_charge_started = False
        self._cp_direct_position = None
        self._cp_location_status = {}
        self._cp_charge_retry_at = 0.0
        self._cp_charge_sample_seq = 0
        self._cp_terminal_ready_status = None
        self._charger_manual_error_handled = False
        self._charger_error_retry_at = 0.0
        self._charger_departure_recovery_hold = False
        self._charger_cp_departure_requested = False
        self._charger_departure_target = ""
        self._charger_manual_alarm_deferred = False
        self._charger_departure_auto_ready = False
        self._charger_departure_mode_checked_at = 0.0
        self._charger_departure_readback = {}
        self._charger_departure_source = ''
        self._charger_departure_requested_at = 0.0
        self._charger_departure_lock = asyncio.Lock()
        self._last_charge_off = {}
        self._camera_charge_completed_target = ""
        self._camera_completed_pose_native = None
        self._charge_departure_pose_samples = 0
        self._charge_departure_pose_stamp = None
        self._high_soc_restore_required = False
        self._high_soc_restore_done = False
        self._high_soc_restore_retry_at = 0.0
        self._high_soc_off_sent = False
        self._move_requested = False
        self._arrived_via_auto_move = False
        self._next_move_retry_at = 0.0
        self._last_wait_reason = ""
        self._terminal_status_since: Optional[float] = None
        self._terminal_status_value: Optional[int] = None
        self._dock_latched = False
        self._dock_target_pose_native: Optional[tuple[float, float, float]] = None
        # Actual docked pose captured on charging=true (not the map CP waypoint).
        # Held after charge power is cut; it is not recaptured while undocking.
        self._dock_reference_pose_native: Optional[tuple[float, float, float]] = None
        self._dock_was_charging = False
        self._dock_release_samples = 0
        self._dock_pose_warning_printed = False
        self._dock_status_reason = "startup: waiting for controller status"
        self._decision_reason = "대기: 자동충전 상태 확인 중"
        self._dock_last_error = ""
        self._dock_last_changed_at = 0.0
        self._post_push_pending = False
        self._post_push_target = ""
        self._post_push_source = ""
        self._post_push_done = False
        self._post_push_attempted = False
        self._post_push_error = ""
        # At or below Low, arm a new automatic charge or navigation retry.
        # If SOC recovers into Low..High before navigation starts (or after a
        # failure/cancel), the stale latch is disarmed. An already in-flight CP
        # move is never interrupted merely because SOC entered the band.
        self._auto_cycle_active = False
        # External/FMS move override. Daekhon SQL movement has priority over
        # automatic charging. Once armed, Charge DO/DO5 stay OFF until the SQL
        # move handshake has fully finished (complete=1 hold, then complete=0)
        # and Lab2M explicitly releases this override.
        self._external_departure_override = False
        self._external_departure_reason = ""
        self._external_departure_serial = 0
        # Exclusive camera-docking automatic cycle (independent from CP navigation).
        self._dock_charge_task: Optional[asyncio.Task] = None
        self._dock_charge_verified = False
        self._dock_charge_retry_at = 0.0
        self._dock_charge_fault_latched = False
        self._dock_charge_last_error = ""
        # A manually invoked dock_charge must retain DO5 dock/departure tracking
        # even when SOC-triggered Auto Charge is disabled.
        self._manual_dock_charge_signal_armed = False
        # Arm only after observing fresh live charging=true. A process restart
        # when already idle must not generate any charger-control command.
        self._charger_restore_seen_seq = 0
        self._charger_restore_armed = False
        self._charger_restore_off_samples = 0
        self._charger_restore_sent = False
        self._charger_restore_status = "OFF" if not config.charger_auto_restore_enabled else "충전 전환 감시 중"

    @property
    def charger_auto_restore_status(self) -> str:
        return str(self._charger_restore_status)

    @property
    def charger_departure_diagnostic(self) -> dict:
        return {
            'version': 'CP_DEPARTURE_V17',
            'requested': self._charger_cp_departure_requested,
            'target': self._charger_departure_target, 'source': self._charger_departure_source,
            'requested_at': self._charger_departure_requested_at,
            'charger_ip': self.config.charger_ip, 'auto_ready': self._charger_departure_auto_ready,
            'status': self.charger_auto_restore_status,
            'readback': dict(self._charger_departure_readback),
            'mode_age_s': (None if not self._charger_departure_mode_checked_at else
                           max(0., time.monotonic() - self._charger_departure_mode_checked_at)),
            'controller_task_id': str(getattr(self.client, '_controller_task_id', '') or ''),
            'controller_target': str(getattr(self.client, '_target_id', '') or ''),
            'controller_navigation_goal': getattr(self.client, '_controller_navigation_goal', None),
            'motion_native': motion_detail(self.client),
            'task_status': self._task_status(),
            'mode3_output_owner': mode3_output_diagnostic(self.client),
        }

    @property
    def last_charge_off(self) -> dict:
        return dict(self._last_charge_off)

    @property
    def last_charge_off_text(self) -> str:
        event = self._last_charge_off
        if not event:
            return '기록 없음'
        return f"{event['message']} · SOC {event['soc']}% / High {event['high_soc']}%"

    def record_charge_off(self, reason: str, message: str) -> None:
        """Persist the reason for a requested OFF, distinct from DO feedback."""
        if reason in {'HIGH_SOC','EXTERNAL_DEPARTURE','CP_DEPARTURE_ALARM_RECOVERY','USER_CHARGE_STOP',
                'EMERGENCY','MOTION_DETECTED','POSE_DEPARTURE_CONFIRMED'}:
            self._operator_charge_emergency_inputs = None
            from .dock_charge_policy import end_hold
            end_hold(self.client,reason)
        if reason in {"HIGH_SOC","EXTERNAL_DEPARTURE","CP_DEPARTURE_ALARM_RECOVERY"}:
            from .dock_motor_charger_hold import cancel
            cancel(self.client,reason)
        if should_block_do2_off(self.client):
            return  # A deferred policy must not overwrite the last real OFF.
        from .vda_position import location
        vda = location(self.client)
        battery = getattr(self.client, '_battery', None)
        try:
            battery = float(battery)
            if not math.isfinite(battery):
                battery = None
        except (TypeError, ValueError):
            battery = None
        self._last_charge_off = {
            'reason': reason, 'message': message, 'requested_at': time.time(),
            'soc': battery, 'high_soc': self.config.high_soc,
            'charging': bool(getattr(self.client, '_charging', False)),
            'vda_available': vda is not None,
            'vda_point': vda['last_node_id'] if vda else '',
            'target_id': str(getattr(self.client, '_target_id', '') or ''),
            'task_status': self._task_status(),
            'vx': getattr(self.client, '_vx', None),
            'vy': getattr(self.client, '_vy', None),
            'w': getattr(self.client, '_w', None),
        }
        from .charge_watch_log import record
        record(self.client,'OFF_REQUEST',dict(self.last_charge_off))
        print(f'[SEER CHARGE OFF] {reason}: {self.last_charge_off_text}')

    def confirm_camera_charge(self) -> None:
        """Called after camera completion, standstill and charging confirmation."""
        self._dock_charge_verified = True
        self._postdock_received_idle=False
        self._camera_completed_pose_native = self._current_pose_native()
        if self._camera_completed_pose_native is not None:
            self._dock_reference_pose_native = self._camera_completed_pose_native
        self._camera_charge_completed_target = str(
            getattr(self.client, '_target_id', '')
            or getattr(self.client, '_pending_station', '')
            or self.config.dock_charge_landmark).strip()
        self._charge_departure_pose_samples = 0
        self._charge_departure_pose_stamp = None

    def begin_camera_dock_session(self) -> None:
        """A newly accepted docking must not inherit an old failed departure."""
        from .high_soc_watch import guard_start
        guard_start(self.client)
        if self._external_departure_override:
            raise RuntimeError('CP 출발 Handshake 진행 중 · 새 카메라 도킹 시작 금지')
        self._camera_completed_pose_native = None
        self._cp_direct_completed_pose_native = None
        self._charger_cp_departure_requested = False
        self._charger_departure_target = ''
        self._charger_departure_source = ''
        self._charger_departure_requested_at = 0.0
        self._charger_departure_auto_ready = False
        self._charger_departure_mode_checked_at = 0.0
        self._charger_departure_readback = {}
        self._charger_manual_error_handled = False
        self._charger_departure_recovery_hold = False
        self._charger_error_retry_at = 0.0

    async def _restore_charger_mode_once(self) -> None:
        """Request AUTO mode once after confirmed charging loss and DO2 OFF.

        SEER confirmed port 19106 / RBK16 API 1001, but an API ACK is not
        physical-mode proof. This operation never releases any movement lock.
        """
        charger_ip = str(self.config.charger_ip or "").strip()
        if not charger_ip:
            self._charger_restore_status = "자동 모드 복귀 불가: 충전기 IP 미등록"
            return
        from .mode3_charger import _wire_call
        from .webui import _SEER_CHARGER_TX_LOCK
        if not _SEER_CHARGER_TX_LOCK.acquire(blocking=False):
            self._charger_restore_status = '자동 모드 복귀 대기: 다른 충전기 작업 진행 중'
            return False
        try:
            # Recheck after claiming the same transaction as START/STOP.
            if (self._actual_do_state(self.config.charge_do) is not False
                    or getattr(self.client, '_charging', False) or not self._robot_stopped()
                    or mode3_output_owned(self.client)):
                self._charger_restore_status = '자동 모드 복귀 보류: 충전/이동/DO2 상태 변경'
                return False
            from .charger_app_manual import send_charger_control
            result = await _wire_call(send_charger_control, charger_ip, "automatic_mode")
        except (OSError, ValueError, TimeoutError) as exc:
            self._charger_restore_status = f"자동 모드 요청 전송 실패: {type(exc).__name__}: {exc}"
        else:
            ack = bool(result.get("acknowledged", False))
            self._charger_restore_status = (
                f"자동 모드 요청 {'API 수락' if ack else '전송됨 · API 응답 미확인'} · "
                "실제 모드 확인 필요 (19106 getStatus 조회)"
            )
        finally:
            _SEER_CHARGER_TX_LOCK.release()
        print("[SEER CHARGER RESTORE]", self._charger_restore_status)
        return bool(result.get('acknowledged')) if 'result' in locals() else False

    async def _tick_charger_auto_restore(self) -> None:
        from .dock_charge_policy import maintaining
        if self._cp_charge_started or self._dock_charge_verified or maintaining(self.client):
            return # The completed Dock owns charge maintenance until High/STOP/departure.
        if self._charger_manual_alarm_deferred:
            return  # deferred 52204 must not fall through to legacy AUTO restore
        if self._high_soc_restore_required or self._high_soc_restore_done:
            return  # the mandatory High-SOC sequence already owns this cycle
        if not self.config.charger_auto_restore_enabled:
            return
        # Only real, freshly sampled controller charging telemetry. Never
        # interpret an absent/stale sample as a charging stop.
        seq = int(getattr(self.client, "_charging_status_seq", 0) or 0)
        age = time.monotonic() - float(getattr(self.client, "_charging_status_at", 0.0) or 0.0)
        if seq <= self._charger_restore_seen_seq or age > 3.0 or age < 0.0:
            return
        self._charger_restore_seen_seq = seq
        if bool(getattr(self.client, "_charging", False)):
            self._charger_restore_armed = True
            self._charger_restore_sent = False
            self._charger_restore_off_samples = 0
            self._charger_restore_status = "충전 중 · 종료 감시 중"
            return
        if not self._charger_restore_armed or self._charger_restore_sent:
            return
        self._charger_restore_off_samples += 1
        if self._charger_restore_off_samples < 3:
            self._charger_restore_status = f"충전 종료 확인 {self._charger_restore_off_samples}/3"
            return
        do_state = self._actual_do_state(self.config.charge_do)
        if do_state is not False:
            self._charger_restore_status = f"충전 종료 감지 · DO{self.config.charge_do} OFF 피드백 대기"
            return
        if await self._restore_charger_mode_once():
            self._charger_restore_armed = False
            self._charger_restore_sent = True

    async def _request_automatic_charger_mode(self) -> dict:
        if mode3_output_owned(self.client):
            raise RuntimeError('MODE3_OUTPUT_OWNED: 카메라3 출력 소유 중 STOP/AUTO 전환 보류')
        if not self.config.charger_ip:
            raise RuntimeError("충전기 IP 미등록")
        from .webui import _charger_execute_sequence
        from .mode3_charger import _wire_call
        result = await _wire_call(_charger_execute_sequence,
            None, self.client.robot_ip, self.config.charger_ip, "automatic_mode", 2, False,
            force_stop_before_auto=True)
        if not result.get("verified"):
            raise RuntimeError(result.get("message", "충전 중단/자동모드 실상태 미확인"))
        return result

    def _robot_stopped(self) -> bool:
        return robot_stopped(self.client)

    async def _ensure_charger_automatic(self) -> None:
        """Confirm physical AUTO before a new manual-CP or camera cycle."""
        from .charger_app_manual import read_charger_app_status
        from .webui import _charger_status_fields, _charger_auto_mode_verified, _charger_is_stopped
        try:
            self._charger_preflight=dict(auto_charge_enabled=self.config.enabled,
                robot_stopped=self._robot_stopped(),motion=motion_detail(self.client),
                external_departure=self._external_departure_override,
                emergency=bool(getattr(self.client,'_emergency',False)),
                blocked=bool(getattr(self.client,'_blocked',False)),checked_at=time.time())
            if not self.config.charger_ip:
                raise RuntimeError("충전기 IP 미등록 · 자동모드 확인 전 시작 금지")
            if (not self._robot_stopped() or self._external_departure_override
                    or getattr(self.client, "_emergency", False) or getattr(self.client, "_blocked", False)):
                raise RuntimeError("AMR 정지/안전 상태 확인 전 모드 전환 대기 · "+motion_detail(self.client)
                    +f" · departure={self._external_departure_override} emergency={getattr(self.client,'_emergency',False)} blocked={getattr(self.client,'_blocked',False)}")
            result = await asyncio.to_thread(read_charger_app_status, self.config.charger_ip,
                connect_timeout_s=10.0, response_timeout_s=10.0)
            physical, initial = _charger_status_fields(result)
            if not self._robot_stopped() or self._external_departure_override or getattr(self.client, "_emergency", False):
                raise RuntimeError("자동모드 준비 중 AMR 이동/안전 조건 변경")
            if not (_charger_auto_mode_verified(physical) and _charger_is_stopped(physical, initial)):
                self._charger_restore_status = "자동충전 준비: 충전 중단 확인 → AUTO 전환 중"
                await self._request_automatic_charger_mode()
            self._charger_restore_status = "자동충전 준비: 충전기 AUTO 실상태 확인 완료"
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            raise ChargerPreparationError(f"충전기 AUTO 준비 실패: {type(exc).__name__}: {exc}") from exc

    def _begin_charge_cycle(self) -> None:
        self._high_soc_restore_required = False
        self._high_soc_restore_done = False
        self._high_soc_restore_retry_at = 0.0
        self._high_soc_off_sent = False

    async def _prepare_camera_charge_enable(self) -> None:
        # A completed camera action has sent STOP; give its live velocity
        # feedback a moment to catch up before the post-PASS AUTO readback.
        def guard():
            if (self._external_departure_override or getattr(self.client, '_emergency', False)
                    or getattr(self.client, '_blocked', False)):
                raise ChargerPreparationError('카메라 PASS 후 AMR 정지/안전 상태 재확인 실패')
        await wait_robot_stopped(self.client, guard=guard)
        await self._ensure_charger_automatic()

    async def _finish_high_soc_charge(self) -> None:
        if not self.config.enabled:
            self._set_decision_reason('Auto Charge OFF · High SOC 충전 종료 안 함')
            return
        if _mode3_policy_deferred(self.client):
            self._set_decision_reason('카메라3 DO2 소유 중 · High SOC 충전 종료는 도킹 완료 뒤 처리')
            return
        # While Auto Charge is enabled High SOC is mandatory, independent of
        # the separate optional charger-mode restore checkbox.
        self._high_soc_restore_required |= bool(self._auto_cycle_active
            or self._dock_charge_verified or self._cp_charge_started
            or self._at_charge_cp() or getattr(self.client, "_charging", False)
            or self._charge_do_state is True)
        if not self._high_soc_off_sent or self._actual_do_state(self.config.charge_do) is True:
            self.record_charge_off('HIGH_SOC', 'High SOC 도달 · 정상 충전 종료 요청')
            response = await self._set_do(self.config.charge_do, False)
            if isinstance(response, Mapping) and response.get('ignored') is True:
                return
            self._charge_do_state = False
            self._high_soc_off_sent = True
        self._cp_charge_started = False
        if self._high_soc_restore_done:
            return
        if not self._high_soc_restore_required:
            self._set_decision_reason("High SOC · DO2 OFF · 자동충전 비동작")
            return
        if time.monotonic() < self._high_soc_restore_retry_at:
            self._set_decision_reason(self._charger_restore_status)
            return
        # Do not change charger mode during robot motion; a cancelled camera
        # task above sends its own safe stop before reaching this point.
        if not self._robot_stopped():
            self._set_decision_reason("High SOC · DO2 OFF · AMR 정지 후 자동모드 전환 대기")
            return
        self._charger_restore_status = "High SOC · 충전 중단 확인 → 충전기 자동모드 전환 중"
        try:
            await self._request_automatic_charger_mode()
        except Exception as exc:
            self._high_soc_restore_retry_at = time.monotonic() + 10.0
            self._charger_restore_status = f"High SOC · DO2 OFF · 자동모드 복귀 실패: {type(exc).__name__}: {exc}"
        else:
            self._high_soc_restore_done = True
            self._charger_restore_armed = False
            self._charger_restore_sent = True
            self._charger_restore_status = "High SOC · 충전 중단/자동모드 실상태 확인 완료 · 다음 Low SOC 대기"
        self._set_decision_reason(self._charger_restore_status)

    def _at_charger_departure_origin(self) -> bool:
        """VDA CP or a still-docked charging session; never a station label."""
        if self._at_charge_cp():
            return True
        dock_session = (self._dock_latched or self._dock_charge_verified
                        or self._cp_charge_started or self._manual_dock_charge_signal_armed)
        if dock_session and bool(getattr(self.client, '_charging', False)):
            return True
        error = self._dock_pose_error() if self._dock_latched else None
        return bool(error is not None
                    and error[0] <= self.config.dock_release_position_tolerance_mm
                    and error[1] <= self.config.dock_release_angle_tolerance_deg)

    def note_navigation_departure(self, target: str, *, source: str = 'navigation-request') -> None:
        """Record a real new request before its API ACK, including rejection.

        Cached completed/failed target IDs alone are not departure requests.
        A named approach that belongs to this camera action is not a departure.
        """
        target = str(target or '').strip()
        if (not target or target == self.config.charge_cp
                or getattr(self.client, '_dock_charge_in_progress', False)):
            return
        if not self._at_charger_departure_origin():
            if '52204' in json.dumps(getattr(self.client, '_controller_alarms', {}) or {}):
                self._charger_departure_source = source + ':origin-unconfirmed'
                self._charger_departure_target = target
                self._charger_restore_status = (f'출발 요청 수신 · 목표 {target} · VDA CP/충전 도킹 증거 확인 대기 '
                                                f'(설정 CP {self.config.charge_cp})')
            return
        self._charger_cp_departure_requested = True
        self._charger_departure_target = target
        self._charger_departure_source = source
        self._charger_departure_requested_at = time.time()
        print(f'[SEER CP DEPARTURE] source={source} target={target} charger={self.config.charger_ip or "UNSET"}')

    def observe_navigation_task(self, previous_target: str, target: str, task_status: int,
                                *, previous_task_id: str = '', task_id: str = '') -> None:
        # External RoboShop/FMS requests bypass our navigation API. A new target
        # in a fresh task response is evidence even if the first state is FAILED.
        # Repeated terminal states for the completed approach remain harmless.
        if task_status not in (1, 2, 3, 5, 6):
            return
        if previous_task_id and task_id and task_id != previous_task_id:
            self.note_navigation_departure(target, source='controller-new-task-id')
        elif previous_target and target != previous_target:
            self.note_navigation_departure(target, source='controller-new-target')

    def observe_navigation_goal(self, previous, goal, task_status):
        # Coordinate moves have no named target; documented route feedback
        # may contain only unfinished_path. Seed the first snapshot quietly.
        if previous is None or previous == goal or task_status not in (1, 2, 3, 5, 6):
            return
        if previous['kind'] == goal['kind'] == 'coordinate':
            change = self._pose_delta(previous['pose'], goal['pose'])
            if change[0] <= 1. and change[1] <= .1:
                return  # Ignore representation jitter in an unchanged goal.
        if goal['kind'] == 'station':
            self.note_navigation_departure(goal['target'], source='controller-new-route-goal')
            return
        from .vda_position import location
        current = location(self.client)
        reference = self._dock_reference_pose_native
        if reference is None and current is not None:
            reference = current['pose_native']
        if reference is None:
            return  # A coordinate must prove a destination away from CP.
        delta = self._pose_delta(goal['pose'], reference)
        if (delta[0] <= self.config.dock_release_position_tolerance_mm
                and delta[1] <= self.config.dock_release_angle_tolerance_deg):
            return
        target = 'coordinate(' + ','.join(f'{v:.6f}' for v in goal['pose']) + ')'
        self.note_navigation_departure(target, source='controller-coordinate-target')

    @trace('NAVIGATION_DEPARTURE', manager=True)
    async def prepare_navigation_departure(self, target: str) -> None:
        """Finish CP charger preparation before sending the owner's move once."""
        self.note_navigation_departure(target)
        if self._charger_cp_departure_requested and (self.config.charger_ip or self.config.mode == 'dock_charge'):
            try:
                await self._prepare_departure_charger_automatic(recheck=True)
            except Exception as exc:
                self._charger_manual_error_handled = False
                self._charger_error_retry_at = time.monotonic() + 10.0
                self._charger_restore_status = f'CP 출발 AUTO 확인 실패: {type(exc).__name__}: {exc}'
                self._set_decision_reason(self._charger_restore_status)
                raise

    async def _release_departure_docked_signal(self) -> None:
        # The 52204 recovery wait must not skip DO5 monitoring. SQL waits for
        # actual DO5 OFF before sending its navigation request.
        if not bool(getattr(self.client, '_charging', False)):
            self._dock_latched = False
            self._dock_confirm_seen = 0
            await self._set_do(self.config.docked_signal_do, False, dock_signal=True)

    async def _prepare_departure_charger_automatic(self, *, recheck: bool = False) -> None:
        if mode3_output_owned(self.client):
            raise RuntimeError('MODE3_OUTPUT_OWNED: 카메라3 완료/중지 뒤 CP 출발 AUTO 준비 가능')
        async with self._charger_departure_lock:
            if mode3_output_owned(self.client):
                raise RuntimeError('MODE3_OUTPUT_OWNED: 카메라3 출력 소유 중 CP 출발 준비 보류')
            if self._charger_departure_auto_ready and (recheck or time.monotonic() - self._charger_departure_mode_checked_at >= 2.):
                from .charger_app_manual import read_charger_app_status
                from .webui import _charger_status_fields, _charger_auto_mode_verified, _charger_is_stopped
                # AUTO proof expires. A new request and an ongoing alarm must
                # inspect the actual charger, which may have returned to MANUAL.
                self._charger_departure_auto_ready = False
                observed = await asyncio.to_thread(read_charger_app_status, self.config.charger_ip,
                    connect_timeout_s=10.0, response_timeout_s=10.0)
                physical, initial = _charger_status_fields(observed)
                self._charger_departure_readback = dict(physical)
                self._charger_departure_mode_checked_at = time.monotonic()
                self._charger_departure_auto_ready = bool(
                    _charger_auto_mode_verified(physical) and _charger_is_stopped(physical, initial))
                if not self._charger_departure_auto_ready:
                    self._charger_manual_error_handled = False
            if not self._charger_departure_auto_ready:
                def guard():
                    if (mode3_output_owned(self.client)
                            or getattr(self.client, '_dock_charge_in_progress', False)
                            or getattr(self.client, '_emergency', False)
                            or getattr(self.client, '_blocked', False)):
                        raise RuntimeError('CP 출발 준비: 도킹 종료/안전 상태 확인 대기')
                await wait_robot_stopped(self.client, guard=guard)
                if not self.config.charger_ip:
                    raise RuntimeError('CP 출발 준비: 충전기 IP 미등록 · AUTO 확인 불가')
                self.record_charge_off('CP_DEPARTURE_ALARM_RECOVERY', 'CP 출발 요청 · 충전 종료 및 AUTO 준비')
                response = await self._set_do(2, False)
                if isinstance(response, Mapping) and response.get('ignored') is True:
                    raise RuntimeError('MODE3_OUTPUT_OWNED: DO2 OFF 보류 · STOP/AUTO 전환 금지')
                self._charge_do_state = False
                self._dock_charge_verified = False
                self._cp_charge_started = False
                self._auto_cycle_active = False
                result = await self._request_automatic_charger_mode()
                self._charger_departure_auto_ready = True
                self._charger_departure_mode_checked_at = time.monotonic()
                self._charger_departure_readback = dict(result.get('readback_19106', {})) if isinstance(result, Mapping) else {}
                self._charger_restore_status = 'CP 출발: 충전 중단/AUTO 실상태 확인 완료'
            await self._release_departure_docked_signal()

    def _charger_departure_requested(self) -> bool:
        if self._charger_cp_departure_requested:
            from .vda_position import location
            # A completed direct navigation releases its context. SQL owns its
            # override until the existing completion handshake releases it.
            if (not self._external_departure_override and location(self.client) is not None
                    and not self._at_charger_departure_origin()
                    and not getattr(self.client, '_charging', False)
                    and self._task_status() in self.IDLE_TASK_STATES):
                self._charger_cp_departure_requested = False
                self._charger_departure_target = ''
                self._charger_departure_recovery_hold = False
                self._charger_manual_error_handled = False
                self._charger_departure_auto_ready = False
                self._charger_departure_source = ''
                self._charger_departure_requested_at = 0.0
                self._charger_departure_readback = {}
                self._charger_departure_mode_checked_at = 0.0
            return self._charger_cp_departure_requested
        if self._external_departure_override and self._at_charger_departure_origin():
            self._charger_cp_departure_requested = True
            return True
        task = self._dock_charge_task
        if (getattr(self.client, '_dock_charge_in_progress', False)
                or (task is not None and not task.done())):
            return False
        # Observe a genuinely active external controller move. Terminal 4/5/6
        # plus a leftover LM target must never interrupt charging after docking.
        target = str(getattr(self.client, '_target_id', '')
                     or getattr(self.client, '_pending_station', '') or '').strip()
        if (self._task_status() in self.ACTIVE_TASK_STATES
                and not (self._dock_charge_verified
                         and target == self._camera_charge_completed_target)):
            self.note_navigation_departure(target)
        return self._charger_cp_departure_requested

    async def _tick_manual_charger_error(self) -> bool:
        """Recover 52204/manual(-3) only for an actual CP departure request.

        Never fabricate an error clear or replay another owner's movement.
        During charging the alarm is observational; normal SOC policy continues.
        """
        alarms = getattr(self.client, "_controller_alarms", {})
        encoded = json.dumps(alarms, ensure_ascii=False).lower()
        age = time.monotonic() - float(getattr(self.client, "_controller_alarms_at", 0.0) or 0.0)
        # SEER may publish only numeric error codes without RoboShop's text.
        import re
        manual_error = re.search(r'(?<!\d)52204(?!\d)', encoded) is not None
        fresh = 0.0 <= age <= 10.0
        departure_requested = self._charger_departure_requested()
        self._charger_manual_alarm_deferred = bool(manual_error and not departure_requested)
        if not departure_requested:
            self._charger_departure_recovery_hold = False
            if manual_error:
                self._charger_restore_status = '52204 수동모드 알림 · 충전 유지 · CP 출발 요청 시에만 STOP/AUTO 복구'
            return False
        if not manual_error:
            if self._charger_departure_recovery_hold and not fresh:
                self._set_decision_reason("52204 복구: 최신 AMR 알림 재조회 대기")
                return True
            self._charger_manual_error_handled = False
            self._charger_departure_recovery_hold = False
            return False
        if not fresh:
            if self._charger_departure_recovery_hold:
                self._set_decision_reason('52204 복구: 최신 AMR 알림 재조회 대기')
            return self._charger_departure_recovery_hold
        self._charger_departure_recovery_hold = True
        if self._charger_manual_error_handled and time.monotonic() >= self._charger_error_retry_at:
            try:
                await self._prepare_departure_charger_automatic()
            except Exception as exc:
                self._charger_manual_error_handled = False
                self._charger_error_retry_at = time.monotonic() + 10.0
                self._charger_restore_status = f'52204 AUTO 실상태 재확인 실패: {type(exc).__name__}: {exc}'
        if self._charger_departure_auto_ready:
            await self._release_departure_docked_signal()
        if self._charger_manual_error_handled or time.monotonic() < self._charger_error_retry_at:
            self._set_decision_reason("52204 복구: AUTO 확인 완료 · AMR 알림 해제 재확인 대기"
                if self._charger_manual_error_handled else self._charger_restore_status)
            return True
        if not self.config.charger_ip:
            self._set_decision_reason("52204 수동모드 오류 복구 대기: 충전기 IP 미등록")
            return True
        # Only cancel the camera task owned by this supervisor. Its finally
        # stops motion and releases DO2 before charger mode can change.
        if self._dock_charge_task is not None:
            await self._cancel_auto_dock_charge()
            self._dock_charge_verified = False
            self._dock_charge_fault_latched = False
            self._dock_charge_last_error = ""
        if getattr(self.client, "_dock_charge_in_progress", False):
            self._set_decision_reason("52204 자동모드 복구: AMR 정지 확인 대기")
            return True
        try:
            self._charger_restore_status = "52204 / 수동모드(-3) 감지 · 충전 중단 → 자동모드 전환 중"
            await self._prepare_departure_charger_automatic()
        except asyncio.CancelledError:
            raise
        except RobotStopPending:
            self._charger_restore_status = '52204 자동모드 복구: AMR 정지 확인 대기 · ' + motion_detail(self.client)
            self._set_decision_reason(self._charger_restore_status)
            return True
        except Exception as exc:
            self._charger_error_retry_at = time.monotonic() + 10.0
            self._charger_restore_status = f"52204 자동모드 복구 실패: {type(exc).__name__}: {exc}"
        else:
            self._charger_manual_error_handled = True
            self._cp_charge_started = False
            self._dock_charge_verified = False
            self._auto_cycle_active = False
            self._charger_restore_status = "52204 복구 · 충전 중단/AUTO 실상태 확인 · AMR 알림 해제 재확인 대기"
        self._set_decision_reason(self._charger_restore_status)
        return True

    @property
    def running(self) -> bool:
        return bool(self._running and self._task is not None and not self._task.done())

    @property
    def dock_status_reason(self) -> str:
        return str(self._dock_status_reason or "")

    @property
    def decision_reason(self) -> str:
        return str(self._decision_reason or "")

    @property
    def dock_last_error(self) -> str:
        return str(self._dock_last_error or "")

    @property
    def dock_latched(self) -> bool:
        return bool(self._dock_latched)

    @property
    def dock_signal_state(self) -> Optional[bool]:
        return self._dock_signal_state

    @property
    def post_push_pending(self) -> bool:
        return bool(self._post_push_pending)

    @property
    def post_push_status(self) -> str:
        if self._post_push_error:
            return f"ERROR: {self._post_push_error}"
        if self._post_push_pending and not self._post_push_done:
            return (
                f"PENDING {self._post_push_source or '-'} -> {self._post_push_target or '-'} "
                f"{self.config.post_push_distance_mm:g}mm @ {self.config.post_push_speed_mps:g}m/s"
            )
        if self._post_push_done:
            return "DONE"
        return "OFF"

    @property
    def auto_cycle_active(self) -> bool:
        return bool(self._auto_cycle_active)

    @property
    def external_departure_override(self) -> bool:
        return bool(self._external_departure_override)

    @trace('EXTERNAL_DEPARTURE', manager=True)
    async def prepare_external_departure(self, *, reason: str = "Daekhon SQL move") -> None:
        """Immediately end charging and reserve control for an external move.

        A SQL/FMS move must be able to leave the charger even when the automatic
        charge hysteresis cycle is active.  Merely writing DO2/DO5 OFF is not
        enough because the next auto-charge poll could re-assert them.  This
        latch cancels the automatic cycle and suppresses its policy until the
        controller shows real departure from the charge CP.
        """

        if mode3_output_owned(self.client):
            raise RuntimeError('MODE3_OUTPUT_OWNED: 카메라3 접점 전진 중 외부 이동 준비 차단 · 중지/취소 후 재요청')
        # Capture CP/dock origin before clearing the charging-session latches.
        if self._at_charger_departure_origin():
            self._charger_cp_departure_requested = True
            self._charger_departure_source = str(reason or 'external-departure')
            self._charger_departure_requested_at = time.time()
        self._external_departure_serial += 1
        self._external_departure_override = True
        self._external_departure_reason = str(reason or "external move")
        await self._cancel_auto_dock_charge()
        self._dock_charge_verified = False
        self._external_departure_reason = str(reason or "external move")
        self._auto_cycle_active = False
        self._move_requested = False
        self._arrived_via_auto_move = False
        self._next_move_retry_at = 0.0
        self._terminal_status_since = None
        self._terminal_status_value = None
        self._post_push_pending = False
        self._post_push_target = ""
        self._post_push_source = ""
        self._post_push_done = False
        self._post_push_attempted = False
        self._post_push_error = ""
        charging_now = bool(getattr(self.client, "_charging", False))
        self._dock_latched = charging_now
        self._dock_confirm_seen = 0
        self._set_decision_reason(
            f"외부 이동 우선: {self._external_departure_reason} · 자동충전 사이클 취소 / Charge DO OFF"
        )
        self._set_dock_reason(
            "external departure: charge power OFF requested; DO5 held while charging=true"
            if charging_now else f"DO5 OFF: external departure override ({self._external_departure_reason})"
        )
        # Force both outputs OFF even if the local caches previously said OFF.
        # The docking output uses controller feedback, while charge DO is also
        # explicitly sent so a manual/automatic charging session is terminated.
        self._charge_do_state = None
        self._dock_signal_state = None
        self.record_charge_off('EXTERNAL_DEPARTURE', f'외부 이동 요청 · {self._external_departure_reason}')
        await self._set_do(self.config.charge_do, False)
        if charging_now:
            await self._update_docked_signal(
                at_cp=self._at_charge_cp(), task_status=self._task_status(), charging=True
            )
        else:
            await self._set_do(self.config.docked_signal_do, False, dock_signal=True)
        io_service = getattr(self.client, "io", None)
        if io_service is not None and hasattr(io_service, "query"):
            try:
                await io_service.query()
            except Exception:
                pass
        # SQL may dispatch as soon as DO5 drops, before the next supervisor
        # iteration or before 52204 is reported. Prepare physical AUTO now.
        if self._charger_cp_departure_requested and (self.config.charger_ip or self.config.mode == 'dock_charge'):
            await self._prepare_departure_charger_automatic()

    async def release_external_departure(self, *, reason: str = "Daekhon SQL handshake complete") -> None:
        """Release after committed move completion and live standstill proof.

        SQL retains complete=True for the host ACK independently. A completed
        ordinary move must not inhibit Low SOC charging indefinitely.
        """

        self._external_departure_override = False
        self._external_departure_reason = ""
        self._charger_cp_departure_requested = False
        self._charger_departure_target = ""
        self._charger_departure_recovery_hold = False
        self._charger_manual_error_handled = False
        self._charger_error_retry_at = 0.0
        self._charger_departure_auto_ready = False
        self._charger_departure_mode_checked_at = 0.0
        self._charger_departure_source = ''
        self._charger_departure_requested_at = 0.0
        self._charger_departure_readback = {}
        self._set_decision_reason(
            f"외부 이동 Handshake 완료: Auto Charge 재개 가능 · {str(reason or '').strip()}"
        )
        self._set_dock_reason("외부 이동 완료: DO5는 실제 도킹 상태에 따라 다시 판정")

    def arm_post_push(self, target: str, *, source: str = "external") -> None:
        """Inhibit DO5 until the requested CP final push is complete."""
        self._post_push_pending = True
        self._post_push_target = str(target or "").strip()
        self._post_push_source = str(source or "external")
        self._post_push_done = False
        self._post_push_attempted = False
        self._post_push_error = ""
        self._dock_latched = False
        self._dock_confirm_seen = 0
        self._set_dock_reason(
            f"DO5 inhibited: final straight push pending for {self._post_push_target or 'CP'}"
        )

    def complete_post_push(self, *, success: bool, error: str = "") -> None:
        self._post_push_attempted = True
        self._post_push_done = bool(success)
        self._post_push_error = "" if success else str(error or "final straight push failed")
        if success:
            self._post_push_pending = False
            self._set_dock_reason("final straight push complete; DO5 dock confirmation may proceed")
        else:
            self._post_push_pending = True
            self._set_dock_reason(f"DO5 OFF: final straight push failed: {self._post_push_error}")

    def _set_decision_reason(self, reason: str) -> None:
        value = str(reason or "").strip()
        if value and value != self._decision_reason:
            self._decision_reason = value
            print(f"[SEER AUTO CHARGE] decision: {value}")
            now=time.monotonic()
            if self.config.enabled and now>=getattr(self,'_charge_decision_log_at',0.):
                self._charge_decision_log_at=now+5.
                from .charge_feedback import charging_sample,soc_fresh
                from .charge_watch_log import record
                record(self.client,'AUTO_DECISION',dict(message=value, low_soc=self.config.low_soc,
                    high_soc=self.config.high_soc, soc_fresh=soc_fresh(self.client),
                    amr_charging=charging_sample(self.client), task_status=self._task_status(),
                    external_departure=self._external_departure_override,
                    cp_departure=self._charger_cp_departure_requested))

    def _set_dock_reason(self, reason: str) -> None:
        value = str(reason or "").strip()
        if value and value != self._dock_status_reason:
            self._dock_status_reason = value
            print(f"[SEER AUTO CHARGE] DOCK status: {value}")

    def start(self) -> Optional[asyncio.Task]:
        # DO5 docking/departure observation must run even when SOC-based Auto
        # Charge and charger-mode restore are disabled. tick() below keeps all
        # automatic movement and DO2 commands behind config.enabled.
        if self.running:
            return self._task
        self._running = True
        self._set_decision_reason(
            f"감시 중: Low SOC {self.config.low_soc:g}% / High SOC {self.config.high_soc:g}% / CP {self.config.charge_cp}"
        )
        self._task = asyncio.create_task(self._run(), name="seer-auto-charge")
        print(
            "[SEER AUTO CHARGE] enabled "
            f"robot={self.client.robot_ip} cp={self.config.charge_cp} "
            f"soc={self.config.low_soc:.1f}->{self.config.high_soc:.1f} "
            f"charge_do={self.config.charge_do} dock_do={self.config.docked_signal_do}"
        )
        return self._task

    async def stop(self) -> None:
        self._running = False
        await self._cancel_auto_dock_charge()
        task = self._task
        self._task = None
        if task is not None and not task.done():
            task.cancel()
            try:
                await task
            except asyncio.CancelledError:
                pass
        # A stale docked signal is unsafe for the robot arm if this supervisor
        # is intentionally stopped while the controller connection is alive.
        if self._dock_signal_state is True and self.client.is_connected():
            try:
                await self.client.io.set_do(self.config.docked_signal_do, False)
                self._dock_signal_state = False
            except Exception as exc:  # noqa: BLE001 - shutdown best effort
                print(f"[SEER AUTO CHARGE] dock DO shutdown failed: {exc}")

    async def _run(self) -> None:
        while self._running:
            interval = self.config.poll_interval_sec
            try:
                await self.tick()
            except Exception as exc:  # Keep telemetry and the charge supervisor alive.
                message = f'자동충전 판단 실패 · {type(exc).__name__}: {exc}'
                self._set_decision_reason(message)
                observation(self, dict(state='WAIT_RETRY', message=message))
                interval = self.config.reconnect_delay_sec
            try:
                await observe_waiting(self)
            except Exception as exc:
                self._charge_watch_log_error=f'읽기 전용 진단 실패: {exc}'
            try:
                check_start_feedback(self)
                check_active_charge(self)
                supervise_log_and_soc(self)
            except Exception as exc:
                self._charge_watch_log_error=f'실제 충전 확인 실패: {exc}'
            await asyncio.sleep(interval)

    async def _cancel_auto_dock_charge(self) -> None:
        task = self._dock_charge_task
        if task is None:
            return
        self._dock_charge_task = None
        if not task.done():
            task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            pass
        except Exception as exc:
            self._set_decision_reason(f"dock_charge 종료: {type(exc).__name__}: {exc}")

    async def _auto_dock_charge_sequence(self) -> None:
        if not self.config.enabled:
            raise ChargerPreparationError('AUTO_CHARGE_DISABLED: 자동충전 OFF · SOC 기반 자동 도킹 시작 금지')
        from .dock_coordination import run,charging_complete
        result=await run(self.client,source='AUTO_CHARGE',mode=self.config.dock_charge_mode,
            action_id='auto-charge-camera-dock',operation=self._auto_dock_charge_sequence_owned)
        if charging_complete(result) and not getattr(self,'_high_soc_stop_latched',False):
            self._dock_charge_verified=True
            self._set_decision_reason('자동충전/SQL 공유 도킹 성공 · charging=true 확인')
        return result

    async def _auto_dock_charge_sequence_owned(self):
        from .dock_charge import run_dock_charge
        self._begin_charge_cycle()
        # Direct CP charging wins before charger preparation or any approach.
        # Recheck after preparation too: VDA may arrive while AUTO is read back.
        if await self._start_direct_cp_if_present():
            return
        await self._ensure_charger_automatic()
        if (self._external_departure_override or not self._robot_stopped()
                or getattr(self.client, "_emergency", False) or getattr(self.client, "_blocked", False)):
            raise ChargerPreparationError("AUTO 준비 뒤 AMR 안전/정지 조건 변경")
        from .vda_position import location
        # The VDA state may have caught up during the physical AUTO readback.
        # Re-evaluate CP before issuing any landmark navigation.
        if await self._start_direct_cp_if_present():
            return
        if location(self.client) is None:
            raise ChargerPreparationError('AUTO 준비 뒤 VDA 최신 위치 재수신 대기')
        from .charge_feedback import soc_fresh
        from .dock_charge_policy import attempt_active
        if (not self.config.enabled or not attempt_active(self.client) and
                (not soc_fresh(self.client) or float(self.client._battery) > self.config.low_soc)):
            self._auto_cycle_active = False
            self._set_decision_reason('자동충전 준비 뒤 Low SOC 조건 해제/최신 SOC 대기 · 새 이동 시작 안 함')
            return
        result=await run_dock_charge(
            self.client,
            landmark=self.config.dock_charge_landmark,
            arrival_check_mode="vda",
            charge_do=self.config.charge_do,
            dock_mode=(self.config.dock_charge_mode if self.config.dock_charge_mode in ("marker_pin_insert", "marker_two_stage", "marker_reapproach", "marker_heading_align") else "marker_charge_creep"),
            post_charge_push_distance_mm=self.config.post_charge_push_distance_mm,
            post_charge_push_speed_mps=self.config.post_charge_push_speed_mps,
            post_charge_target_dz_mm=self.config.post_charge_target_dz_mm,
            max_runtime_s=300.0,
            action_id="auto-charge-camera-dock",
            before_charge_enable=self._prepare_camera_charge_enable,
        )
        self._dock_charge_verified = True
        self._set_decision_reason("자동충전 성공 · charging=true 확인")
        return result

    async def _start_direct_cp_if_present(self) -> bool:
        from .cp_charge_position import approach_blocked, arm
        if not self._at_charge_cp():
            from .vda_position import state_sample
            vda = state_sample(self.client)
            at_cp_node = bool(vda is not None and str(vda.get('last_node_id') or '').strip().casefold() == self.config.charge_cp.strip().casefold())
            if at_cp_node or approach_blocked(self):
                raise ChargerPreparationError('VDA 충전 CP 위치 재확인 대기 · LM 재이동 금지')
            return False
        arm(self)
        flight = getattr(self.client, '_dock_flight_status', None)
        if isinstance(flight, dict):
            flight['kind'] = 'CP_CHARGE'
        await self._start_cp_manual_charge()
        self._cp_charge_started = True
        self._cp_charge_sample_seq = int(getattr(self.client, '_charging_status_seq', 0) or 0)
        self._cp_charge_retry_at = time.monotonic() + 30.0
        self._set_decision_reason(f'VDA 충전 CP {self.config.charge_cp} · 이동/카메라 생략 · DO2 ON · 수동 충전 시작 API 수락')
        if self._dock_charge_task is asyncio.current_task():
            self._dock_charge_task = None
        return True

    def _cp_charge_safe(self) -> bool:
        return not self._cp_charge_block_reason()

    def _charge_safety_block_reason(self, *, stationary_emc=None) -> str:
        from .operator_charge_start import emergency_inputs
        client = self.client
        physical, driver, soft = emergency_inputs(client)
        if stationary_emc is not None:
            inputs = (physical, driver, soft)
            if not all(type(value) is bool for value in inputs) or not any(inputs) or stationary_emc != inputs:
                return '물리·드라이버·소프트 EMC 실상태를 재확인해야 합니다'
        elif getattr(client, '_emergency', False):
            if physical is True:return '물리 비상정지(EMC)가 켜져 있습니다'
            if driver is True:return '드라이버 EMC가 켜져 있습니다'
            if soft is True:return '소프트 비상정지가 켜져 있습니다'
            return '비상정지 입력이 켜져 있습니다'
        if getattr(client, '_motor_fault_present', False):return '모터 오류가 남아 있습니다'
        if getattr(client, '_blocked', False):return '컨트롤러 BLOCKED가 켜져 있습니다'
        return ''

    def _cp_charge_block_reason(self, *, stationary_emc=None) -> str:
        from .operator_charge_start import other_start_active
        if other_start_active(self):return 'WebUI 수동 충전 요청을 처리 중입니다'
        from .high_soc_watch import restart_blocked
        client = self.client
        if not self.config.enabled:return '자동충전 사용 설정이 꺼져 있습니다'
        if not client.is_connected():return 'AMR 연결이 끊겼습니다'
        if restart_blocked(client):return 'High SOC 충전 종료 상태를 유지 중입니다'
        if self._external_departure_override or self._charger_cp_departure_requested:return '충전 위치 출발 요청을 처리 중입니다'
        if getattr(self, '_operator_charge_stop', False) or getattr(client, '_mode3_output_stop_requested', False):
            return '사용자 충전 중단 또는 정지 요청이 유지 중입니다'
        if getattr(client, '_dock_charge_in_progress', False):return '카메라 도킹 작업이 실행 중입니다'
        safety_reason = self._charge_safety_block_reason(stationary_emc=stationary_emc)
        if safety_reason:return safety_reason
        if self.config.mode == 'dock_charge' or stationary_emc is not None:
            from .vda_position import state_sample
            vda = state_sample(client)
            if vda is None:return '최신 VDA 위치를 받지 못했습니다'
            if vda.get('driving'):return 'VDA가 AMR 이동 중으로 보고했습니다'
            if stationary_emc is not None and (vda.get('driving') is not False or
                    str(vda.get('last_node_id') or '').strip().casefold()!=self.config.charge_cp.strip().casefold()):
                return f'VDA에서 충전 위치 {self.config.charge_cp}와 정지 상태를 확인할 수 없습니다'
        if not self._at_charge_cp():return f'VDA에서 설정된 충전 위치 {self.config.charge_cp}가 확인되지 않았습니다'
        from .charge_feedback import soc_fresh
        if not soc_fresh(client):return '최신 SOC를 받지 못했습니다'
        battery = float(client._battery)
        if battery >= self.config.high_soc:return '배터리가 High SOC 이상입니다'
        if stationary_emc is not None and battery > self.config.low_soc and not (self._cp_charge_started or self._dock_charge_verified):
            return '배터리가 Low SOC보다 높아 새 자동충전 시작 조건을 기다립니다'
        task_status = self._task_status()
        if task_status not in self.IDLE_TASK_STATES and not (
                task_status in self.TERMINAL_ERROR_STATES and task_status == self._cp_terminal_ready_status):
            return f'이전 작업 종료를 확인하지 못했습니다 (Task {task_status})'
        if not self._robot_stopped():
            return 'AMR 속도 피드백에서 실제 정지를 확인하지 못했습니다 · ' + motion_detail(client)
        return ''

    async def _tick_emc_cp_charge(self, at_cp: bool) -> bool:
        """Handle charging at the confirmed CP with any active EMC inputs."""
        from .operator_charge_start import emergency_inputs
        emergency = emergency_inputs(self.client)
        if not at_cp or not any(value is True for value in emergency):
            return False
        if not self.config.charger_ip:
            self._record_emc_charge_block('충전기 IP가 설정되지 않았습니다')
            return True
        await self._cp_task_ready()
        reason = self._cp_charge_block_reason(stationary_emc=emergency)
        if reason:
            self._record_emc_charge_block(reason)
            return True
        from .verified_charge_keep import tick as reconcile_charge
        await reconcile_charge(self, stationary_emc=emergency)
        report = getattr(self, '_charge_keep_diagnostic', {}) or {}
        if report.get('state') in {'START_REQUESTED','CHARGING'}:
            self._cp_charge_started = self._auto_cycle_active = True
        emc_label = '·'.join(name for name, enabled in zip(('물리','드라이버','소프트'), emergency) if enabled) + ' EMC'
        self._set_decision_reason(f'{emc_label} 중 {self.config.charge_cp} 자동충전 · '
                                  + (report.get('message') or '충전 상태 확인 대기'))
        return True

    def _record_emc_charge_block(self, reason: str) -> None:
        message = f'DO2 ON·충전기 START 미전송 · {reason}'
        self._set_decision_reason(message)
        observation(self, dict(state='START_NOT_SENT', message=message))

    async def _cp_task_ready(self) -> bool:
        self._cp_terminal_ready_status = None
        status = self._task_status()
        if status in self.IDLE_TASK_STATES:
            self._terminal_status_since = None
            self._terminal_status_value = None
            return True
        if status in self.TERMINAL_ERROR_STATES and await self._camera_terminal_task_ready(status):
            self._cp_terminal_ready_status = status
            return True
        return False

    async def _start_cp_manual_charge(self) -> None:
        from .dock_coordination import active, run
        owner = active(self.client)
        if owner and owner['task'] is asyncio.current_task():
            return await self._start_cp_manual_charge_owned()
        return await run(self.client, source='AUTO_CHARGE', mode=self.config.dock_charge_mode,
            action_id='auto-charge-direct-cp', operation=self._start_cp_manual_charge_owned, kind='CP_CHARGE')

    async def _start_cp_manual_charge_owned(self) -> None:
        if not await self._cp_task_ready():
            raise RuntimeError('CP 충전 시작: 이전 작업 종료/정지 실시간 확인 대기')
        reason = self._cp_charge_block_reason()
        if reason:
            raise RuntimeError(f'충전기 START 미전송 · {reason}')
        self._begin_charge_cycle()
        position=getattr(self,'_cp_direct_position',None) or {}
        if (not self._cp_charge_started and not position.get('start_requested')
                and not getattr(self.client,'_charging',False)
                and float(self.client._battery)>self.config.low_soc):
            raise RuntimeError('CP_LOW_SOC_CLEARED: Low SOC 조건 해제 · 새 START 보류')
        from .webui import _SEER_CHARGER_TX_LOCK
        if not _SEER_CHARGER_TX_LOCK.acquire(blocking=False):
            raise RuntimeError("다른 충전기 제어 요청이 진행 중입니다")
        self._cp_wire_start_issued=False
        from .dock_motor_charger_hold import arm_direct_cp
        from .verified_charge_keep import ChargerStatusUnverified
        arm_direct_cp(self.client)
        try:
            await self._send_cp_manual_charge()
        except ChargerStatusUnverified:
            # DO2 already has physical readback. A missing charger reply is a
            # recoverable session, not a request to release the parked AMR.
            self._cp_charge_started = True
            raise
        except (Exception, asyncio.CancelledError):
            # Issued TCP work has been drained by _wire_call. STOP is last
            # while ownership is still held; a late START cannot follow it.
            from .mode3_charger import stop_manual_contact_charger
            try:
                if self._cp_wire_start_issued:
                    await stop_manual_contact_charger(self.client, lock_held=True,
                        timeout_s=3., failure_cleanup=True)
            except Exception as cleanup:
                self._cp_cleanup_error = str(cleanup)
            from .dock_motor_charger_hold import retain_on_motor_fault, cancel
            if not retain_on_motor_fault(self.client):cancel(self.client,'CP_START_ABORT')
            await self._set_do(self.config.charge_do, False)
            raise
        finally:
            _SEER_CHARGER_TX_LOCK.release()

    async def _send_cp_manual_charge(self) -> None:
        """At CP: physical DO2 ON -> manual readback -> explicit START.

        SQL docking=0/1 is deliberately not a prerequisite. Each awaited
        step rechecks CP, stopped state, SOC, safety and departure ownership.
        """
        from .charger_app_manual import send_charger_control, read_charger_app_status
        from .mode3_charger import _wire_call
        from .verified_charge_keep import ChargerStatusUnverified

        def guard():
            reason = self._cp_charge_block_reason()
            if reason:
                raise RuntimeError(f'CP 충전 시작 보류 · {reason}')
            position = self._cp_direct_position or {}
            if (not self._cp_charge_started and not self._cp_wire_start_issued
                    and not position.get('start_requested') and not getattr(self.client, '_charging', False)
                    and float(self.client._battery) > self.config.low_soc):
                raise RuntimeError('CP_LOW_SOC_CLEARED: 준비 중 SOC가 Low 기준을 넘어 START를 보내지 않았습니다')

        async def command(action):
            guard()
            if action == 'start_charge':
                self._cp_wire_start_issued=True
                from .dock_motor_charger_hold import note_start
                note_start(self.client)
                if self._cp_direct_position is not None:
                    self._cp_direct_position['start_requested'] = True
            result = await _wire_call(send_charger_control, self.config.charger_ip, action,
                                            connect_timeout_s=10.0, response_timeout_s=10.0)
            guard()
            if not result.get("acknowledged"):
                raise RuntimeError(f"충전기 {action} API 미수락: {result.get('detail', '')}")

        async def read_status():
            guard()
            try:
                result = await _wire_call(read_charger_app_status, self.config.charger_ip,
                    connect_timeout_s=.5, response_timeout_s=1., total_timeout_s=2.)
            except (OSError, EOFError, ValueError) as exc:
                guard()
                raise ChargerStatusUnverified(f'19106 getStatus 실상태 확인 실패 · {exc or type(exc).__name__}') from exc
            guard()
            physical = result.get("status")
            if not result.get("read_success") or not isinstance(physical, Mapping):
                diagnostic = result.get('detail') or result.get('response_stage') or '유효한 상태 응답 없음'
                raise ChargerStatusUnverified(f'19106 getStatus 실상태 확인 실패 · {diagnostic}')
            return physical

        guard()
        # The local DO cache is not evidence of current physical output.
        await self.client.io.set_do(2, True)
        from .dock_motor_charger_hold import note_do2_on
        note_do2_on(self.client)
        self._charge_do_state = True
        query = getattr(self.client.io, "query", None)
        if not callable(query):
            raise RuntimeError("CP 충전 시작: API1013 DO2 실출력 조회 불가")
        feedback = await query()
        if not isinstance(feedback, Mapping) or feedback.get("ret_code", 0) not in (0, None):
            raise RuntimeError("CP 충전 시작: API1013 응답 오류")
        outputs = feedback.get("DO", feedback.get("do", [])) if isinstance(feedback, Mapping) else []
        if not isinstance(outputs, list):
            raise RuntimeError("CP 충전 시작: API1013 DO 목록 없음")
        on = False
        for index, item in enumerate(outputs):
            if isinstance(item, Mapping):
                if str(item.get("id", index)) == "2":
                    on = item.get("valid", True) in (True, 1, "true", "True", "1") and item.get("status") in (True, 1, "true", "True", "1")
            elif index == 2:
                on = item in (True, 1, "true", "True", "1")
        if not on:
            raise RuntimeError("CP 충전 시작: DO2 ON 실출력 미확인")
        physical = await read_status()
        if physical.get("is_manual") is not True:
            # Changing from AUTO while power may be flowing uses the same
            # STOP -> two stopped observations -> MODE order as the manual UI.
            await command("stop_charge")
            stopped = 0
            for _ in range(20):
                physical = await read_status()
                try:
                    current = float(physical.get("output_current"))
                except (TypeError, ValueError):
                    current = float("nan")
                mode = str(physical.get("charging_mode", "")).upper()
                equipment = str(physical.get("equipment_status", "")).upper()
                output_stopped = math.isfinite(current) and abs(current) <= .3 and (
                    mode in {"NOT_CHARGING", "IDLE", "STANDBY"}
                    or (mode in {"SEMI_AUTO_CHARGE", "SEMI_AUTO_CHARGING"}
                        and equipment in {"STANDBY", "IDLE", "STOPPED"}))
                stopped = stopped + 1 if output_stopped else 0
                if stopped >= 2:
                    break
                await asyncio.sleep(.4)
            if stopped < 2:
                raise RuntimeError("CP 충전 시작: 충전기 정지 실상태 2회 미확인")
            await command("manual_mode")
            for _ in range(3):
                physical = await read_status()
                if physical.get("is_manual") is True:
                    break
                await asyncio.sleep(.2)
            else:
                raise RuntimeError("CP 충전 시작: 수동 모드 실상태 미확인")
        await command("start_charge")  # start=true, stop=false, manual=true

    async def _tick_cp_charge_if_ready(self) -> bool:
        from .charge_feedback import charging_sample,read_charging
        if not self._at_charge_cp():
            from .cp_charge_position import approach_blocked
            if approach_blocked(self):
                self._set_decision_reason('VDA 충전 CP 위치 재확인 대기 · 기존 직접 충전 위치 유지 · LM 재이동 금지')
                return True
            self._cp_charge_started = False
            self._cp_charge_retry_at = 0.0
            return False
        if self._auto_cycle_active and self._dock_charge_verified:
            # Camera-3 has already issued MANUAL + START after DO2 confirmation.
            # Do not restart its completed charging session through CP policy.
            return False
        if not getattr(self.client, "_battery_known", False):
            return False
        battery = float(getattr(self.client, "_battery", float("nan")))
        if not math.isfinite(battery):
            return False
        if battery >= self.config.high_soc:
            self._cp_charge_started = False
            self._cp_charge_retry_at = 0.0
            return False
        if battery > self.config.low_soc and not self._auto_cycle_active and not self._dock_charge_verified:
            return False
        if not self.config.charger_ip:
            if self.config.mode == "dock_charge":
                self._set_decision_reason("CP 자동충전 대기: 충전기 IP 미등록 · LM 재이동 안 함")
                return True
            return False  # legacy integrations without an AppCharger
        # A SQL/manual/automatic camera docking owns the final insertion,
        # including its configured seating distance. Do not interrupt it with charger mode work.
        task = self._dock_charge_task
        if getattr(self.client, "_dock_charge_in_progress", False) or (task is not None and not task.done()):
            return False
        from .cp_charge_position import arm
        arm(self)
        if not await self._cp_task_ready():
            self._set_decision_reason(f'충전기 START 미전송 · 이전 작업 종료/정지 재확인 중 (Task {self._task_status()})')
            return True
        reason = self._cp_charge_block_reason()
        if reason:
            self._set_decision_reason(f'충전기 START 미전송 · {reason}')
            return True
        self._auto_cycle_active = True
        now = time.monotonic()
        previously_charging=charging_sample(self.client)
        if not self._cp_charge_started and previously_charging is None and getattr(self.client,'_charging',False):
            try:previously_charging=await read_charging(self.client)
            except Exception:
                # An unverifiable old true must not be treated as current charge.
                pass
        if self._cp_charge_started or previously_charging is True:
            # Take over monitoring an existing charge without a STOP/AUTO cycle.
            self._cp_charge_started = True
            from .verified_charge_keep import tick as reconcile_cp_charge
            await reconcile_cp_charge(self)
            self._set_decision_reason('CP 자동충전: '+getattr(self,'_charge_keep_status','현재 AMR 충전 확인 대기'))
            return True
        if now < self._cp_charge_retry_at:
            return True
        from .verified_charge_keep import ChargerStatusUnverified
        try:
            self._set_decision_reason(f"VDA 충전 CP {self.config.charge_cp} 직접 충전: 이동 생략 → DO2 ON → 수동 모드 확인 → 충전 시작 (SQL docking=0/1 동일)")
            await self._start_cp_manual_charge()
        except ChargerStatusUnverified as exc:
            self._set_decision_reason(f'CP 자동충전: 충전기 통신 재연결 대기 · DO2 ON · {exc}')
            return True
        except Exception as exc:
            self._cp_charge_retry_at = time.monotonic() + 10.0
            self._set_decision_reason(f"CP 자동충전 실패: {type(exc).__name__}: {exc}")
            if should_block_do2_off(self.client):
                self._set_decision_reason('이전 CP 충전 시작 작업 종료 · 현재 카메라3 DO2 소유권 유지')
                return True
            try:
                self.record_charge_off('CP_CHARGE_START_FAILED', f'CP 충전 시작 실패 · {type(exc).__name__}: {exc}')
                response = await self._set_do(2, False)
                if not isinstance(response, Mapping) or response.get('ignored') is not True:
                    self._charge_do_state = False
            except Exception as off_exc:
                self._set_decision_reason(f"CP 자동충전 실패: {exc} · DO2 OFF 실패: {off_exc}")
            # No navigation or unverified successful docking follows this error.
            return True
        self._cp_charge_started = True
        self._cp_charge_sample_seq = int(getattr(self.client, "_charging_status_seq", 0) or 0)
        self._cp_charge_retry_at = time.monotonic() + 30.0
        self._set_decision_reason("CP 자동충전: DO2 ON · 수동 모드 확인 · 충전 시작 API 수락 · 실제 charging 감시")
        from .charge_watch_log import record
        record(self.client,'CP_START_REQUESTED',dict(message=self.decision_reason,amr_charging=getattr(self.client,'_charging',None)))
        return True

    async def _camera_terminal_task_ready(self, task_status: Optional[int]) -> bool:
        """Gate a *new* camera-charge cycle after a latched failed/canceled task.

        SEER may retain STATUS_TASK=5/6 after the prior job has ended.  Camera
        charging used to wait forever for 0/4, unlike the classic CP flow.
        Never mutate controller task state, cancel another task, or bypass the
        camera charge interlocks.  Require a stopped robot, a stable terminal
        state, and a fresh STATUS_TASK response before a new LM navigation.
        """
        if task_status in self.IDLE_TASK_STATES:
            self._terminal_status_since = None
            self._terminal_status_value = None
            return True
        if task_status not in self.TERMINAL_ERROR_STATES:
            self._terminal_status_since = None
            self._terminal_status_value = None
            self._set_decision_reason(
                f"dock_charge 대기: Task {task_status} "
                "(진행 중 또는 상태 미확인) · 기존 작업 종료 대기"
            )
            return False

        label = "Failed" if task_status == 5 else "Canceled"
        # Task 5/6 alone is NOT enough to prove that it is safe to navigate.
        # If the chassis is still moving, restart the stability interval.
        if not self._robot_stopped():
            self._terminal_status_since = None
            self._terminal_status_value = None
            self._set_decision_reason(
                f"dock_charge 대기: Task {task_status}({label})이지만 "
                f"주행 상태({motion_detail(self.client)}) · 정지 확인 전 이동 금지")
            return False

        now = time.monotonic()
        if self._terminal_status_value != task_status or self._terminal_status_since is None:
            self._terminal_status_value = task_status
            self._terminal_status_since = now
        elapsed = max(0.0, now - self._terminal_status_since)
        timeout = max(0.0, float(self.config.terminal_status_timeout_sec))
        if elapsed < timeout:
            self._set_decision_reason(
                f"dock_charge 대기: Task {task_status}({label}) 이전 작업 종료 상태 "
                f"안정화 {elapsed:.1f}/{timeout:.1f}초"
            )
            return False

        # Cached task state alone can be stale. Recheck the controller before
        # releasing a new LM command (failure to query must fail CLOSED).
        getter = getattr(self.client, "get_task_status", None)
        if not callable(getter):
            self._set_decision_reason("dock_charge 대기: 컨트롤러 Task 재조회 API 없음")
            return False
        try:
            latest = await getter()
            if not isinstance(latest, Mapping) or "task_status" not in latest:
                raise ValueError("STATUS_TASK 응답에 task_status 없음")
            live_status = int(latest["task_status"])
        except Exception as exc:
            self._set_decision_reason(
                f"dock_charge 대기: Task {task_status}({label}) "
                f"컨트롤러 재조회 실패 ({type(exc).__name__}: {exc})"
            )
            return False
        if live_status not in self.IDLE_TASK_STATES | self.TERMINAL_ERROR_STATES:
            self._terminal_status_since = None
            self._terminal_status_value = None
            self._set_decision_reason(
                f"dock_charge 대기: 실시간 Task {live_status} · 새 LM 이동 금지"
            )
            return False
        if live_status in self.TERMINAL_ERROR_STATES and live_status != task_status:
            self._terminal_status_since = None
            self._terminal_status_value = None
            self._set_decision_reason(
                f"dock_charge 대기: Task {task_status} → {live_status} 변경 · 재안정화"
            )
            return False
        # 0/4, or a controller-confirmed stable 5/6, is safe to *request* a
        # new navigation; its actual acceptance/completion stays with the SEER
        # navigation service. Do not overwrite _task_status locally.
        self._set_decision_reason(
            f"dock_charge Task {task_status}({label}) 종료 상태 "
            f"{elapsed:.1f}초 안정 + 실시간 확인 · LM 이동 시작 가능"
        )
        return True

    async def _check_classic_cp_charge(self) -> None:
        """Classic CP arrival allows the controller first chance to charge."""
        if (not self._robot_stopped() or getattr(self.client,'_emergency',False)
                or getattr(self.client,'_blocked',False) or getattr(self.client,'_motor_fault_present',False)):
            return
        now=time.monotonic()
        if self._arrived_via_auto_move and self._move_requested:
            self._cp_charge_retry_at=now+5.
        if now<self._cp_charge_retry_at:return
        from .charge_feedback import read_charging
        from .charge_watch_log import observation
        try:
            charging=await read_charging(self.client)
            if charging is False and self.config.enabled and not self._external_departure_override:
                self._charge_do_state=None
                await self._set_do(self.config.charge_do,True)
                self._cp_charge_retry_at=now+10.
            observation(self,dict(state='CHARGING' if charging is True else 'WAIT_CHARGING',
                amr_charging=charging,message='충전 CP의 실제 AMR 충전 상태'))
        except Exception as exc:
            self._cp_charge_retry_at=now+3.
            observation(self,dict(state='WAIT_RETRY',message=f'충전 CP 피드백 재조회 대기 · {exc}'))

    async def _tick_auto_camera_charge(self) -> None:
        """Separate SOC-gated camera charging, never falls back to a CP move."""
        from .dock_charge_policy import maintaining
        from .charge_feedback import charging_sample
        soc_enabled=self.config.enabled
        if not self.config.enabled and not maintaining(self.client):
            self._set_decision_reason('Auto Charge OFF · Low SOC 자동 도킹 시작 안 함')
            return
        if soc_enabled and not bool(getattr(self.client, "_battery_known", False)):
            self._set_decision_reason("dock_charge 대기: 배터리 SOC 미수신")
            return
        battery = getattr(self.client, "_battery", None) if soc_enabled else None
        if soc_enabled and battery is None:
            return
        if soc_enabled: battery = float(battery)
        if soc_enabled and not math.isfinite(battery):
            self._set_decision_reason("dock_charge 대기: 유효 SOC 미수신")
            return
        if soc_enabled and battery >= self.config.high_soc:
            await self._cancel_auto_dock_charge()
            await self._finish_high_soc_charge()
            self._auto_cycle_active = False
            self._dock_charge_verified = False
            self._move_requested = False
            self._dock_charge_retry_at = 0.0
            self._dock_charge_fault_latched = False
            self._dock_charge_last_error = ""
            self._terminal_status_since = None
            self._terminal_status_value = None
            return
        if self._dock_charge_verified:
            from .vda_position import location
            vda = location(self.client)
            off_reason = ''
            from .operator_charge_start import emergency_inputs
            approved_emergency = getattr(self, '_operator_charge_emergency_inputs', None)
            if not getattr(self.client, '_emergency', False):
                self._operator_charge_emergency_inputs = None
            if (getattr(self.client, '_emergency', False) and not
                    (approved_emergency is not None and approved_emergency == emergency_inputs(self.client))):
                off_reason = 'EMERGENCY'
            elif self._charger_cp_departure_requested:
                off_reason = 'CP_DEPARTURE_REQUEST'
            # Completed charging belongs to explicit command intent. Pneumatic
            # clamping, velocity feedback and pose changes alone are not a
            # departure request. DO5's independent position latch is unchanged.
            if off_reason:
                messages = {
                    'EMERGENCY': '비상정지 · 충전 종료 요청',
                    'CP_DEPARTURE_REQUEST': 'CP 출발 요청 · 충전 종료 요청',
                }
                self.record_charge_off(off_reason, messages[off_reason])
                await self._set_do(self.config.charge_do, False)
                self._dock_charge_verified = False
                self._auto_cycle_active = False
                self._set_decision_reason(messages[off_reason] + ' · DO2 OFF')
                return
            # Repair this completed session; SOC limits apply only with Auto ON.
            if getattr(self.client, '_mode3_output_stop_requested', False):
                self._set_decision_reason('사용자 정지 · 충전 재시작 안 함')
                return
            from .verified_charge_keep import tick as reconcile_verified_charge
            if await reconcile_verified_charge(self) is False:return
            from .postdock_motion import status as postdock_motion_status
            charge_label=('dock_charge 충전 유지' if (getattr(self,'_charge_keep_diagnostic',{}) or {}).get('state')=='CHARGING'
                else 'dock_charge 충전 복구/확인 대기')
            self._set_decision_reason(f"{charge_label}: "+(f"SOC {battery:g}%" if soc_enabled else 'Auto Charge OFF · SOC 제어 제외')
                + ' · '+postdock_motion_status(self)
                + (' · '+self._charge_keep_status if getattr(self,'_charge_keep_status','') else '')
                + (' · VDA 갱신 대기(이탈 판정 안 함)' if vda is None else ''))
            return
        if not soc_enabled:
            self._set_decision_reason('Auto Charge OFF · Low/High SOC 충전 제어 안 함')
            return
        if not self._auto_cycle_active:
            if battery > self.config.low_soc:
                self._set_decision_reason("dock_charge 대기: SOC가 Low 기준 초과")
                return
            self._auto_cycle_active = True
        # A moving camera-dock task may finish even if SOC rises into Low..High.
        task = self._dock_charge_task
        if task is not None:
            if not task.done():
                self._set_decision_reason("dock_charge 진행 중: VDA 위치 확인 → LM 접근 → 카메라 3번 PASS → DO2 ON → 수동 충전 시작 → IMU 직진")
                return
            self._dock_charge_task = None
            try:
                task.result()
            except asyncio.CancelledError:
                self._dock_charge_fault_latched = True
                self._dock_charge_last_error = "작업 취소됨"
                output = 'DO2 유지(모터 0x2000)' if (getattr(self.client, '_dock_charge_status', {}) or {}).get('do2_retained_motor_0x2000') else 'DO2 OFF'
                self._set_decision_reason(f"dock_charge 취소됨 · {output} · 수동 재확인 필요")
            except ChargerPreparationError as exc:
                self._dock_charge_retry_at = asyncio.get_running_loop().time() + 10.0
                self._set_decision_reason(f"충전기 AUTO 준비 재확인 대기: {exc}")
            except Exception as exc:
                self._dock_charge_last_error = f"{type(exc).__name__}: {exc}"
                from .charge_feedback import retryable_dock_failure
                self._dock_charge_fault_latched = not retryable_dock_failure(self.client, exc)
                self._dock_charge_retry_at = asyncio.get_running_loop().time() + 10.0
                self._set_decision_reason(f"dock_charge 실패 · {self._dock_charge_last_error}")
                from .charge_watch_log import record
                record(self.client, 'AUTO_DOCK_FAILED', dict(reason=self._dock_charge_last_error,
                    retry_pending=not self._dock_charge_fault_latched))
            return
        # Never retry a failed camera docking in a tight loop near the wall.
        # Recovery requires disabling/re-enabling Auto Charge or a new full SOC cycle.
        if self._dock_charge_fault_latched:
            self._set_decision_reason(f"dock_charge 오류 잠금 · {self._dock_charge_last_error or '원인 확인 필요'} · Auto Charge 재설정 및 현장 확인 필요")
            return
        # A failed camera session is not replaced with ordinary CP navigation.
        if battery > self.config.low_soc:
            self._auto_cycle_active = False
            return
        now = asyncio.get_running_loop().time()
        if now < self._dock_charge_retry_at:
            self._set_decision_reason(f"dock_charge 재시도 대기 · {self._dock_charge_last_error}")
            return
        if bool(getattr(self.client, "_dock_charge_in_progress", False)):
            self._set_decision_reason("dock_charge 수동 실행 중 · 중복 실행 차단")
            return
        safety_reason = self._charge_safety_block_reason()
        if safety_reason:
            self._set_decision_reason(f'카메라 도킹 시작 대기 · {safety_reason}')
            return
        task_status = self._task_status()
        if not await self._camera_terminal_task_ready(task_status):
            return
        # A robot already drawing charge must not get a second approach move.
        if charging_sample(self.client) is True or bool(getattr(self.client, "_charging", False)):
            from .charge_feedback import read_charging
            try:
                charging = await read_charging(self.client)
            except Exception as exc:
                self._set_decision_reason(f"dock_charge 대기: 최신 충전 상태 조회 실패 · {exc}")
                return
            if charging is not False:
                self._set_decision_reason("dock_charge 대기: 실제 충전 중 또는 확인 중 · 중복 LM 이동 차단")
                return
        # This entry point is also used while camera status is being polled.
        # It must enforce CP priority itself, not rely only on tick() ordering.
        from .cp_charge_position import approach_blocked
        if approach_blocked(self):
            if not await self._tick_cp_charge_if_ready():
                self._set_decision_reason(f'VDA 충전 CP {self.config.charge_cp} · 기존 충전 확인 대기 · LM 재이동 금지')
            return
        from .vda_position import location, point_match
        vda = location(self.client)
        if vda is not None and not str(vda.get('last_node_id') or '').strip():
            self._set_decision_reason('VDA 포인트 이름 미수신 · 새 LM 이동/도킹 금지 · 위치 재확인 대기')
            return
        if vda is not None and str(vda.get('last_node_id') or '').strip().casefold() == self.config.charge_cp.strip().casefold():
            self._set_decision_reason('VDA 충전 CP · DO5와 무관하게 제자리 충전 우선 · LM 이동/재도킹 금지')
            return
        if vda is None:
            self._set_decision_reason("자동충전 대기: VDA 위치 수신/초기화 확인 중 (controller current_station 사용 안 함)")
            return
        if vda.get('driving'):
            self._set_decision_reason('자동충전 대기: VDA driving=true · 이동 완료 대기')
            return
        at_landmark, _, _ = point_match(self.client, self.config.dock_charge_landmark)
        self._set_decision_reason(f"VDA {vda['last_node_id'] or '좌표'} · SOC {battery:g}% · AUTO 준비 → "
            + ("즉시 카메라 도킹" if at_landmark else f"{self.config.dock_charge_landmark} 이동 후 카메라 도킹"))
        self._dock_charge_task = asyncio.create_task(self._auto_dock_charge_sequence(), name="seer-auto-dock-charge")

    def _actual_do_state(self, do_id: int) -> Optional[bool]:
        """Return the latest controller-reported DO state when available."""
        cache = getattr(getattr(self.client, "io", None), "cache", None)
        latest = getattr(cache, "latest", None)
        if not isinstance(latest, dict):
            return None
        channels = latest.get("DO")
        if not isinstance(channels, list):
            return None
        target = int(do_id)
        for item in channels:
            if not isinstance(item, dict):
                continue
            try:
                if int(item.get("id")) != target:
                    continue
            except (TypeError, ValueError):
                continue
            if item.get("valid") is False:
                return None
            return bool(item.get("status", False))
        return None

    async def _set_do(self, do_id: int, desired: bool, *, dock_signal: bool = False):
        if int(do_id) == 2 and not desired and should_block_do2_off(self.client):
            return ignored_do2_off_response(self.client, source='auto_charge._set_do')
        cached = self._dock_signal_state if dock_signal else self._charge_do_state
        actual = self._actual_do_state(do_id)
        # For the robot-arm docking interlock, controller feedback wins over the
        # local cache.  This re-asserts DO5 if the adapter/controller was
        # restarted and the physical output dropped while our latch stayed ON.
        if cached is desired and (actual is None or actual is desired):
            return
        try:
            result = await self.client.io.set_do(do_id, desired)
            if isinstance(result, Mapping) and result.get('ignored') is True:
                return result  # Suppression must not fabricate an OFF cache.
        except Exception as exc:
            if dock_signal:
                self._dock_last_error = f"DO{int(do_id)} write failed: {type(exc).__name__}: {exc}"
                self._set_dock_reason(self._dock_last_error)
            raise
        if dock_signal:
            self._dock_signal_state = desired
            self._dock_last_error = ""
            self._dock_last_changed_at = time.time()
        else:
            self._charge_do_state = desired
        role = "DOCK" if dock_signal else "CHARGE"
        print(f"[SEER AUTO CHARGE] {role} DO{do_id}={'ON' if desired else 'OFF'}")

    def _at_charge_cp(self) -> bool:
        if self.config.mode != 'dock_charge':
            return str(getattr(self.client, '_station', '') or '').strip() == self.config.charge_cp
        from .cp_charge_position import match
        return match(self)

    def _controller_cp_evidence(self, task_status: Optional[int]) -> tuple[bool, str]:
        """Return CP evidence that survives common controller/UI state differences."""
        cp = self.config.charge_cp
        station = str(getattr(self.client, "_station", "") or "").strip()
        if station == cp:
            return True, "current_station"
        # An explicit controller station different from the charge CP is
        # authoritative.  Do not let stale completed_target / pending CP fields
        # re-latch DO5 after the AMR has already arrived at LM5 (or any other LM).
        # Without this veto the sequence could chatter: LM5 releases DO5, stale
        # target=CP7 confirms it again, then LM5 releases it again.
        if station:
            return False, f"current_station={station}"
        if task_status in self.IDLE_TASK_STATES or task_status is None:
            target = str(getattr(self.client, "_target_id", "") or "").strip()
            if target == cp:
                return True, "completed_target"
            pending = str(getattr(self.client, "_pending_station", "") or "").strip()
            if pending == cp:
                return True, "completed_pending_target"
        return False, ""

    def _task_status(self) -> Optional[int]:
        raw = getattr(self.client, "_task_status", None)
        try:
            return None if raw is None else int(raw)
        except (TypeError, ValueError):
            return None

    @staticmethod
    def _wrap_pi(angle: float) -> float:
        return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi

    def _charge_cp_pose_native(self) -> Optional[tuple[float, float, float]]:
        """Return the configured CP pose in native SEER units (m/rad).

        The live map cache is authoritative.  Once resolved, the pose is cached
        so a transient map refresh cannot drop the robot-arm docking latch.
        """
        if self._dock_target_pose_native is not None:
            return self._dock_target_pose_native

        cp = self.config.charge_cp
        nodes = getattr(self.client, "_map_nodes", {}) or {}
        node = nodes.get(cp) if isinstance(nodes, dict) else None
        if isinstance(node, (tuple, list)) and len(node) >= 3:
            try:
                pose = (
                    self.client.position_to_native(float(node[0])),
                    self.client.position_to_native(float(node[1])),
                    self.client.angle_to_native(float(node[2])),
                )
                self._dock_target_pose_native = pose
                return pose
            except (TypeError, ValueError, AttributeError):
                pass

        # Fallback to the raw .smap payload, whose point coordinates are already
        # metres/radians.  This also supports startup before _map_nodes is built.
        raw = getattr(self.client, "_map_raw", {}) or {}
        points = raw.get("advancedPointList") if isinstance(raw, dict) else None
        if isinstance(points, list):
            for item in points:
                if not isinstance(item, dict) or str(item.get("instanceName", "")).strip() != cp:
                    continue
                pos = item.get("pos")
                if not isinstance(pos, dict):
                    continue
                try:
                    pose = (float(pos["x"]), float(pos["y"]), float(item.get("dir", 0.0)))
                except (KeyError, TypeError, ValueError):
                    continue
                self._dock_target_pose_native = pose
                return pose
        return None

    def _current_pose_native(self) -> Optional[tuple[float, float, float]]:
        # A constructor's default 0,0,0 pose is not localization evidence.
        if not bool(getattr(self.client, "_location_known", False)):
            return None
        try:
            pose = (
                self.client.position_to_native(float(getattr(self.client, "_x"))),
                self.client.position_to_native(float(getattr(self.client, "_y"))),
                self.client.angle_to_native(float(getattr(self.client, "_th"))),
            )
            return pose if all(math.isfinite(v) for v in pose) else None
        except (TypeError, ValueError, AttributeError):
            return None

    def _pose_delta(
        self, current: tuple[float, float, float], reference: tuple[float, float, float]
    ) -> tuple[float, float]:
        return (
            math.hypot(current[0] - reference[0], current[1] - reference[1]) * 1000.0,
            abs(math.degrees(self._wrap_pi(current[2] - reference[2]))),
        )

    def _dock_pose_error(self) -> Optional[tuple[float, float]]:
        pose = self._current_pose_native()
        target = self._dock_reference_pose_native or self._charge_cp_pose_native()
        if pose is None or target is None:
            return None
        return self._pose_delta(pose, target)

    def _cp_recovery_pose_error(self) -> Optional[tuple[float, float]]:
        """Physical proof for CP recovery if no recorded charging anchor exists.

        The Roboshop station label may stay at CP after an actual departure.
        Accept either the CP map pose or the EXPECTED forward post-push pose,
        rather than the station label on its own.  If either the controller
        localization or the mapped CP pose is absent, CP recovery is unproven.
        """
        pose = self._current_pose_native()
        target = self._charge_cp_pose_native()
        if pose is None or target is None:
            return None
        errors = [self._pose_delta(pose, target)]
        # Preserve legacy classic CP recovery around its nominal post-push
        # position even after a restart loses the post-push runtime flag.
        # Marker-camera docking uses ONLY the mapped CP coordinate.
        if self.config.mode == "classic":
            distance_m = float(self.config.post_push_distance_mm) / 1000.0
            expected_push = (
                target[0] + distance_m * math.cos(target[2]),
                target[1] + distance_m * math.sin(target[2]),
                target[2],
            )
            errors.append(self._pose_delta(pose, expected_push))
        return min(errors, key=lambda error: error[0])

    def _cp_recovery_pose_valid(self, *, release_window: bool = False) -> bool:
        error = self._cp_recovery_pose_error()
        pos_limit = (self.config.dock_release_position_tolerance_mm if release_window
                     else self.config.dock_position_tolerance_mm)
        yaw_limit = (self.config.dock_release_angle_tolerance_deg if release_window
                     else self.config.dock_angle_tolerance_deg)
        return bool(error is not None and (
            error[0] <= float(pos_limit) and error[1] <= float(yaw_limit)
        ))

    def _moving_away_from_cp(self, task_status: Optional[int]) -> bool:
        try:
            speed_mps = abs(self.client.position_to_native(float(getattr(self.client, "_speed", 0.0))))
            yaw_rate = abs(self.client.angle_to_native(float(getattr(self.client, "_w", 0.0))))
        except (TypeError, ValueError, AttributeError):
            speed_mps, yaw_rate = 0.0, 0.0
        if speed_mps > 0.01 or yaw_rate > math.radians(0.5):
            return True
        pending = str(getattr(self.client, "_pending_station", "") or "").strip()
        return bool(task_status in self.ACTIVE_TASK_STATES and pending and pending != self.config.charge_cp)

    def _sql_cp_docked(self) -> bool:
        """Only a live Daekhon SQL docking=1 at this robot's CP is evidence.

        WebUI and Adapter run in separate processes. The SQL bridge publishes
        an atomic, short-lived read-only snapshot; absent, disconnected or
        stale SQL can never assert DO5. Never interpret docking=0 as departure.
        """
        snapshot_path = str(self.config.sql_dock_snapshot_path or "").strip()
        if not snapshot_path:
            return False
        try:
            payload = json.loads(Path(snapshot_path).read_text(encoding="utf-8"))
            if not isinstance(payload, dict):
                return False
            age = time.time() - float(payload.get("sampled_at", 0))
            interval = float(payload.get("poll_interval_sec", 0.25))
            max_age = max(3.0, min(12.0, 4.0 * interval))
            if not 0 <= age <= max_age:
                return False
            return bool(
                payload.get("connected") is True
                and payload.get("online") is True
                and payload.get("amr_docking") is True
                and str(payload.get("amr_currentP", "")).strip().casefold()
                    == str(self.config.charge_cp).strip().casefold()
                and str(payload.get("robot_ip", "")).strip() == str(self.client.robot_ip).strip()
            )
        except (OSError, ValueError, TypeError, json.JSONDecodeError):
            return False

    async def _update_docked_signal(self, *, at_cp: bool, task_status: Optional[int], charging: bool) -> None:
        """DO5: charging wins; charge cutoff alone never means undocking.

        After charging ends, require two consecutive out-of-range live pose
        measurements (position > release mm OR yaw > release deg).  Speed or
        motion flags are intentionally NOT prerequisites: the robot may have
        stopped after leaving the docking position.  CP station labels alone
        cannot override a measured departure.
        The explicit SQL/FMS departure override is separate: it intentionally
        releases the interlock before commanding movement.
        """
        if bool(getattr(self.client, "_mode5_stage2_pending", False)):
            self._set_dock_reason("DO5 OFF: 5번 2차 정답/정지 확인 대기")
            await self._set_do(self.config.docked_signal_do, False, dock_signal=True)
            return
        pose = self._current_pose_native()
        station = str(getattr(self.client, "_station", "") or "").strip()

        # First priority, even if a CP post-push was armed. Save the actual
        # charging location rather than the CP map waypoint; this also handles
        # a final 20 mm straight push after Path Nav completes.
        if charging:
            if not self._dock_was_charging:
                self._dock_reference_pose_native = pose
            elif self._dock_reference_pose_native is None and pose is not None:
                self._dock_reference_pose_native = pose
            if self._cp_charge_started and pose is not None:
                self._cp_direct_completed_pose_native = self._dock_reference_pose_native
            self._dock_was_charging = True
            self._dock_release_samples = 0
            self._dock_latched = True
            self._dock_confirm_seen = self.config.dock_confirm_count
            self._set_dock_reason("DO5 ON: charging=true (highest priority); actual charging pose saved")
            await self._set_do(self.config.docked_signal_do, True, dock_signal=True)
            return

        # SQL docking=1 at CP is an independent positive docking signal, even
        # with Auto Charge OFF or charging=false. Require live map-based pose
        # inside the configured DO5 ON tolerance; SQL currentP alone can lag.
        # External departure and in-progress camera alignment are vetoed in tick.
        if self._sql_cp_docked() and self._cp_recovery_pose_valid():
            if not self._dock_latched:
                self._dock_reference_pose_native = pose
            self._dock_was_charging = False
            self._dock_release_samples = 0
            self._dock_latched = True
            self._dock_confirm_seen = self.config.dock_confirm_count
            self._set_dock_reason(
                f"DO5 ON: SQL amr_docking=1 + {self.config.charge_cp} "
                "+ live CP pose confirmed"
            )
            await self._set_do(self.config.docked_signal_do, True, dock_signal=True)
            return

        if self._dock_was_charging:
            self._dock_was_charging = False
            self._dock_release_samples = 0
            # Cutting charge power alone does not indicate undocking.

        if self._post_push_pending and not self._post_push_done and not self._dock_latched:
            self._dock_confirm_seen = 0
            self._set_dock_reason("DO5 OFF: final straight push pending (not charging)")
            await self._set_do(self.config.docked_signal_do, False, dock_signal=True)
            return

        # Already docked: maintain DO5 through high-SOC cutoff, station changes,
        # task-status changes, speed jitter, and transient localization drift.
        # Only a confirmed physical departure may release the latch.
        if self._dock_latched:
            # Charging may have been observed while localization was missing.
            # Never turn an arbitrary *later* pose into the docking anchor:
            # validate it against the CP map/expected post-push pose first.
            if self._dock_reference_pose_native is None and pose is not None:
                recovery_error = self._cp_recovery_pose_error()
                if recovery_error is not None and self._cp_recovery_pose_valid(release_window=True):
                    self._dock_reference_pose_native = pose
                else:
                    self._dock_release_samples += 1
                    reason = (
                        f"{recovery_error[0]:.1f} mm/{recovery_error[1]:.3f} deg"
                        if recovery_error else "CP map pose unavailable"
                    )
                    if self._dock_release_samples >= 2:
                        self._dock_latched = False
                        self._dock_confirm_seen = 0
                        self._set_dock_reason(
                            f"DO5 OFF: unverifiable charging anchor; "
                            f"live-vs-CP/post-push={reason} (2 polls)"
                        )
                        await self._set_do(self.config.docked_signal_do, False, dock_signal=True)
                    else:
                        self._set_dock_reason(
                            f"DO5 ON: charging anchor missing; "
                            f"live-vs-CP/post-push={reason}, confirm=1/2"
                        )
                        await self._set_do(self.config.docked_signal_do, True, dock_signal=True)
                    return
            # A successful camera dock establishes its actual insertion pose.
            # Reconstructed sessions without that proof retain the map CP
            # fallback; charge cutoff by itself does not release either latch.
            direct = getattr(self, '_cp_direct_completed_pose_native', None)
            anchor = self._camera_completed_pose_native if self._camera_completed_pose_native is not None else direct
            if anchor is not None:
                error=self._pose_delta(pose,anchor) if pose is not None else None
            elif self.config.mode == "dock_charge" or self._manual_dock_charge_signal_armed:
                error = self._cp_recovery_pose_error()
            else:
                error = (
                    self._pose_delta(pose, self._dock_reference_pose_native)
                    if pose is not None and self._dock_reference_pose_native is not None else None
                )
            out_of_bounds = bool(error and (
                error[0] > self.config.dock_release_position_tolerance_mm
                or error[1] > self.config.dock_release_angle_tolerance_deg
            ))
            # Charging has already been checked above.  A sustained pose
            # departure is enough to release DO5 even if the AMR is now idle.
            # Invalid/missing pose cannot contribute to an OFF decision.
            if out_of_bounds:
                self._dock_release_samples += 1
            else:
                self._dock_release_samples = 0

            if self._dock_release_samples >= 2:
                self._dock_latched = False
                self._dock_confirm_seen = 0
                self._set_dock_reason(
                    f"DO5 OFF: confirmed dock pose departure {error[0]:.1f} mm/"
                    f"{error[1]:.3f} deg (2 consecutive polls); station={station or '-'}"
                )
                await self._set_do(self.config.docked_signal_do, False, dock_signal=True)
            else:
                detail = (
                    f"{error[0]:.1f} mm/{error[1]:.3f} deg" if error else "pose unavailable"
                )
                self._set_dock_reason(
                    f"DO5 ON: charging ended/stopped; dock latch held; delta={detail}; "
                    f"release-confirm={self._dock_release_samples}/2 "
                    f"(speed independent)"
                )
                await self._set_do(self.config.docked_signal_do, True, dock_signal=True)
            return

        # Not latched: do not re-arm from a stale CP name if we already have a
        # previous physical dock reference and the robot remains outside it.
        # A new real charging=true event may always establish a fresh reference.
        if self._dock_reference_pose_native is not None:
            if pose is None:
                self._dock_confirm_seen = 0
                self._set_dock_reason("DO5 OFF: previous dock pose exists but live localization unavailable")
                await self._set_do(self.config.docked_signal_do, False, dock_signal=True)
                return
            delta = self._pose_delta(pose, self._dock_reference_pose_native)
            if (delta[0] > self.config.dock_release_position_tolerance_mm
                or delta[1] > self.config.dock_release_angle_tolerance_deg):
                self._dock_confirm_seen = 0
                self._set_dock_reason(
                    f"DO5 OFF: outside saved charging pose {delta[0]:.1f} mm/"
                    f"{delta[1]:.3f} deg; station={station or '-'} ignored"
                )
                await self._set_do(self.config.docked_signal_do, False, dock_signal=True)
                return

        # An adapter restart loses the in-memory charging anchor.  Station CP
        # alone is NOT proof of physical docking; inspect live x/y/yaw against
        # mapped CP and its optional post-push final pose before re-latching.
        camera_cp_mode = self.config.mode == "dock_charge" or self._manual_dock_charge_signal_armed
        # RoboShop may still report LM1 after relative-camera creep docking.
        # In camera mode, a live pose near the mapped CP is stronger evidence
        # than a stale station label. Classic mode preserves its station veto.
        if station and station != self.config.charge_cp and not camera_cp_mode:
            self._dock_confirm_seen = 0
            self._set_dock_reason(
                f"DO5 OFF: current_station={station} is not charge CP {self.config.charge_cp}"
            )
            await self._set_do(self.config.docked_signal_do, False, dock_signal=True)
            return

        stationary = not self._moving_away_from_cp(task_status)
        controller_at_cp, controller_source = self._controller_cp_evidence(task_status)
        error = self._cp_recovery_pose_error()
        pose_verified = self._cp_recovery_pose_valid()
        # CP label alone must NOT reassert DO5 when the AMR has drifted away,
        # even if current_station=CP7 remains stuck.  Require live, stationary
        # and physically-near dock evidence for every non-charging relatch.
        if pose_verified and stationary and (camera_cp_mode or controller_at_cp or not station):
            self._dock_confirm_seen += 1
            source = (
                f"RoboShop map CP {self.config.charge_cp} + live AMR pose"
                if camera_cp_mode else
                f"{controller_source or 'verified CP pose'} + physical CP/post-push pose"
            )
            if self._dock_confirm_seen >= self.config.dock_confirm_count:
                self._dock_latched = True
                if self._dock_reference_pose_native is None:
                    self._dock_reference_pose_native = pose
                self._dock_release_samples = 0
                self._set_dock_reason(f"DO5 ON: {source} confirmed {self.config.dock_confirm_count} polls")
                await self._set_do(self.config.docked_signal_do, True, dock_signal=True)
            else:
                self._set_dock_reason(
                    f"DO5 pending: {source}, confirm {self._dock_confirm_seen}/"
                    f"{self.config.dock_confirm_count}"
                )
            return

        self._dock_confirm_seen = 0
        detail = f"{error[0]:.1f} mm/{error[1]:.3f} deg" if error else "pose/CP map unavailable"
        self._set_dock_reason(
            f"DO5 OFF: charging=false; station={station or '-'} insufficient; "
            f"physical CP/post-push error={detail} "
            f"(entry limit {self.config.dock_position_tolerance_mm:g} mm/"
            f"{self.config.dock_angle_tolerance_deg:g} deg)"
        )
        await self._set_do(self.config.docked_signal_do, False, dock_signal=True)

    async def _perform_auto_post_push_if_ready(
        self, *, at_cp: bool, task_status: Optional[int]
    ) -> None:
        if not self.config.post_push_enabled:
            return
        if not self._arrived_via_auto_move or not at_cp:
            return
        if task_status not in self.IDLE_TASK_STATES:
            return
        if self._post_push_done or self._post_push_attempted:
            return
        if bool(getattr(self.client, "_emergency", False)):
            self._set_dock_reason("DO5 inhibited: final straight push waiting for emergency release")
            return
        if not self._post_push_pending:
            self.arm_post_push(self.config.charge_cp, source="auto-charge")
        self._post_push_attempted = True
        self._set_dock_reason(
            f"DO5 inhibited: auto-charge final push {self.config.post_push_distance_mm:g} mm "
            f"@ {self.config.post_push_speed_mps:g} m/s"
        )
        if self._dock_signal_state is not False:
            await self._set_do(self.config.docked_signal_do, False, dock_signal=True)
        try:
            await self.client.move_straight_mm(
                self.config.post_push_distance_mm, self.config.post_push_speed_mps
            )
        except Exception as exc:
            self.complete_post_push(
                success=False, error=f"{type(exc).__name__}: {exc}"
            )
            print(f"[SEER AUTO CHARGE] final straight push failed: {exc}")
            return
        self.complete_post_push(success=True)
        print(
            "[SEER AUTO CHARGE] final straight push complete "
            f"{self.config.post_push_distance_mm:g} mm @ {self.config.post_push_speed_mps:g} m/s"
        )

    @trace('AUTO_CHARGE', manager=True, policy=True)
    async def tick(self) -> None:
        """Evaluate one policy iteration using the latest cached SEER status."""
        from . import low_soc_cp_retry
        if (not self.config.enabled or self._external_departure_override or self._charger_cp_departure_requested
                or getattr(self, '_operator_charge_stop', False)
                or getattr(self.client, '_mode3_output_stop_requested', False)):
            low_soc_cp_retry.cancel(self)
        from .dock_motor_charger_hold import pending as motor_charge_pending,cancel as cancel_motor_charge,termination_reason
        hold=getattr(self.client,'_dock_motor_charger_hold',None)
        if isinstance(hold,dict) and hold.get('retained') and hold.get('armed'):
            ending=termination_reason(self.client,hold)
            if ending:
                self.record_charge_off('MOTOR_HOLD_END_'+ending,'충전 유지 정상 종료: '+ending)
                cancel_motor_charge(self.client,ending)
        # Recovery's own software EMC can also set raw emergency=True. Never
        # turn its saved DO2 target OFF while it is deliberately resetting EMC.
        from .high_soc_watch import tick as maintain_high_soc_stop
        if await maintain_high_soc_stop(self):
            low_soc_cp_retry.cancel(self)
            return
        if bool(getattr(getattr(self.client,'motor_recovery',None),'active',False)):
            self._set_decision_reason('52135 모터 복구 중 · DO2/충전 유지 의도 보존 · 자동충전 종료 판정 보류')
            return
        if motor_charge_pending(self.client):
            task=self._dock_charge_task
            if task is not None and task.done():
                self._dock_charge_task=None
                error=None if task.cancelled() else task.exception()
                self._dock_charge_fault_latched=True
                self._dock_charge_last_error=str(error or '모터 0x2000 · 도킹 중단 · 자동 재시작 안 함')
            completed=(getattr(self.client,'_dock_charge_status',{}) or {}).get('state')=='success'
            self._set_decision_reason('도킹 완료 후 모터 0x2000 · 기존 충전기/DO2/DO5 유지 · 주행 정지' if completed
                else '모터 0x2000 · 충전기/DO2 유지 · 도킹 주행/DO5 완료는 새 확인 필요')
            return
        hold=getattr(self.client,'_dock_motor_charger_hold',None)
        if isinstance(hold,dict) and hold.get('retained') and hold.get('armed'):
            # A failed guard can be transient (owned EMC, missing speed/IO).
            # Retain the intent and pause; positive restoration still requires
            # the existing fresh safety and standstill checks.
            self._set_decision_reason('모터 복구 후 충전 유지 일시 보류 · 안전/이동/실상태 재확인 · DO2 OFF 목표로 변경 안 함')
            return
        from .dock_charge_policy import attempt_active
        from .operator_charge_start import other_start_active
        if other_start_active(self):
            self._set_decision_reason('수동 충전 재시작 실상태 확인 중 · 자동충전 중복 준비 보류')
            return
        if attempt_active(self.client):
            self._set_decision_reason('카메라 도킹 진행 중 · 충전 신호 포함 완료 확인 후 SOC 판단 · 자동충전/복귀 간섭 보류')
            return
        if _mode3_policy_deferred(self.client):
            self._set_decision_reason('카메라3 DO2 소유 중 · 자동충전/High SOC/STOP·AUTO 정책은 도킹 완료 뒤 처리')
            return
        if not self.client.is_connected():
            self._set_decision_reason("대기: AMR 연결이 오프라인입니다")
            return
        from .dock_coordination import active,snapshot
        flight=active(self.client)
        if flight and snapshot(self.client).get('source')!='AUTO_CHARGE':
            self._set_decision_reason('SQL/카메라 도킹이 충전 준비부터 단독 실행 중 · 자동충전 중복 시작 보류')
            return
        if await self._tick_manual_charger_error():
            return
        if (self._charger_cp_departure_requested
                and (self.config.charger_ip or self.config.mode == 'dock_charge')):
            # A delayed/absent 52204 must not restart Low-SOC charging between
            # STOP/AUTO and the actual departure. SQL retains its own hold too.
            try:
                if time.monotonic() >= self._charger_error_retry_at:
                    await self._prepare_departure_charger_automatic()
            except Exception as exc:
                self._charger_error_retry_at = time.monotonic() + 10.0
                self._charger_restore_status = f'CP 출발 AUTO 준비 실패: {type(exc).__name__}: {exc}'
            self._set_decision_reason(self._charger_restore_status or 'CP 출발 AUTO 준비 대기')
            return
        await self._tick_charger_auto_restore()
        from .dock_charge_policy import maintaining
        if (not self.config.enabled and maintaining(self.client) and self._dock_charge_verified
                and not self._external_departure_override and not getattr(self,'_operator_charge_stop',False)):
            await self._update_docked_signal(at_cp=self._at_charge_cp(),task_status=self._task_status(),
                charging=bool(getattr(self.client,'_charging',False)))
            await self._tick_auto_camera_charge()
            return
        if not self.config.enabled:
            # SQL/FMS departure veto must also hold with Auto Charge OFF.
            # Charging must first cease; only then may DO5 be released for move.
            if self._external_departure_override:
                charging = bool(getattr(self.client, "_charging", False))
                await self._set_do(self.config.charge_do, False)
                if charging:
                    await self._update_docked_signal(
                        at_cp=self._at_charge_cp(), task_status=self._task_status(), charging=True
                    )
                    self._set_decision_reason("SQL 출발: 충전 전류 종료 대기 · DO5 ON 유지")
                else:
                    self._dock_latched = False
                    self._dock_confirm_seen = 0
                    await self._set_do(self.config.docked_signal_do, False, dock_signal=True)
                    self._set_decision_reason("SQL 출발 인터록: DO2/DO5 OFF 유지")
                return
            # Pre-dock charger enable may make charging=true while the robot is
            # still creeping.  DO5 is an external docking-position interlock:
            # never assert it before visual alignment is confirmed.
            if (bool(getattr(self.client, "_dock_charge_in_progress", False))
                    and not bool(getattr(self.client, "_dock_charge_camera_aligned", False))):
                if self._dock_signal_state is True:
                    await self._set_do(self.config.docked_signal_do, False, dock_signal=True)
                self._set_decision_reason("수동 dock_charge: 카메라 정렬 중 DO5 보류")
                return
            # Manually invoked dock_charge must keep DO5 on after charge power
            # cutoff and release it upon measured departure; never start Auto
            # Charge or assert charge DO2 from this branch.
            charging = bool(getattr(self.client, "_charging", False))
            await self._update_docked_signal(
                at_cp=self._at_charge_cp(),
                task_status=self._task_status(),
                charging=charging,
            )
            # DO5 monitoring is independent of SOC navigation and charging DO2.
            if not charging and not self._dock_latched and self._dock_reference_pose_native is not None:
                self._manual_dock_charge_signal_armed = False
            self._set_decision_reason("Auto Charge OFF · DO5 실제 충전/CP/SQL 도킹·이탈 감시 중")
            return

        from .charge_feedback import soc_fresh
        if not soc_fresh(self.client):
            await self._update_docked_signal(at_cp=self._at_charge_cp(),task_status=self._task_status(),
                charging=bool(getattr(self.client, '_charging', False)))
            self._set_decision_reason('최신 유효 SOC 수신 대기 · 새 자동 이동/충전 START 보류 · 도킹 신호 감시 유지'
                + (f' · {self._soc_feedback_error}' if getattr(self, '_soc_feedback_error', '') else ''))
            return

        if getattr(self, '_operator_charge_stop', False):
            # Only a fully verified charger STOP (not EMC, cancelAction,
            # departure or a pending/failed STOP) is superseded by Low SOC.
            if (getattr(self, '_operator_charge_stop_verified', False)
                    and float(self.client._battery) <= self.config.low_soc
                    and not self._external_departure_override
                    and not self._charger_cp_departure_requested
                    and not getattr(self.client, '_mode3_output_stop_requested', False)):
                self._operator_charge_stop = False
                self._operator_charge_stop_verified = False
                self._auto_cycle_active = self._cp_charge_started = False
                self._cp_charge_retry_at = 0.
                from .charge_watch_log import record
                record(self.client, 'LOW_SOC_OPERATOR_STOP_RELEASE', dict(message='확인된 수동 충전 STOP 유지 해제 · Low SOC 자동충전 재평가'))
            else:
                await self._update_docked_signal(at_cp=self._at_charge_cp(),task_status=self._task_status(),
                    charging=bool(getattr(self.client, '_charging', False)))
                self._set_decision_reason('사용자 충전 중단 유지 · Auto ON/Low SOC 및 STOP 실확인 시 재시작 · 안전/출발 차단 유지')
                return

        # Reconstruct the robot-arm docking interlock before SOC is available.
        # On a fresh process start STATUS_LOC / STATUS_TASK / STATUS_BATTERY do
        # not necessarily arrive in the same poll, and DO5 must reflect the
        # current physical CP state rather than waiting for a valid battery SOC.
        task_status = self._task_status()
        at_cp = self._at_charge_cp()
        charging = bool(getattr(self.client, "_charging", False))

        if self._external_departure_override:
            # SQL owns motion until stop-confirmed arrival is committed and
            # the Adapter verifies live idle/safety/standstill. Host ACK of the
            # separate completion bit is no longer required to resume charging.
            self._auto_cycle_active = False
            self._move_requested = False
            await self._set_do(self.config.charge_do, False)
            if charging:
                # Never assert departure while current is still reported as flowing.
                # SqlBridge will wait for physical DO5 OFF before navigation.
                await self._update_docked_signal(
                    at_cp=at_cp, task_status=task_status, charging=True
                )
                self._set_decision_reason(
                    "외부 이동: 충전 전원 OFF 요청, charging=true 해제 대기 · DO5 ON 유지"
                )
            else:
                # Explicit FMS departure differs from mere high-SOC charge
                # cutoff: DO5 must be released BEFORE external navigation.
                self._dock_latched = False
                self._dock_confirm_seen = 0
                await self._set_do(self.config.docked_signal_do, False, dock_signal=True)
                self._set_decision_reason(
                    "외부 이동 우선: SQL 이동 종료/실정지 확인 대기 · Charge DO/DO5 OFF 유지"
                )
                self._set_dock_reason(
                    f"DO5 OFF: external move hold ({self._external_departure_reason or 'Daekhon SQL move'})"
                )
            return

        # Charger DO may now be ON during final visual approach.  Do NOT
        # interpret an early charging=true sample as camera-dock completion:
        # DO5 is an external docked interlock, not the charger-enable output.
        # Keep DO5 OFF until the camera controller confirms DOCKED.  The
        # existing Auto Charge task may still be polled while docking.
        if (bool(getattr(self.client, "_dock_charge_in_progress", False))
                and not bool(getattr(self.client, "_dock_charge_camera_aligned", False))):
            if self._dock_signal_state is True:
                self._set_dock_reason("DO5 OFF: dock_charge camera alignment in progress")
                await self._set_do(self.config.docked_signal_do, False, dock_signal=True)
            if self.config.mode == "dock_charge":
                await self._tick_auto_camera_charge()
            else:
                self._set_decision_reason("dock_charge 액션 실행 중 · 카메라 정렬 완료 전 DO5 보류")
            return

        if self.config.mode == 'dock_charge':
            from .vda_position import state_sample
            vda = state_sample(self.client)
            at_cp_node = bool(vda is not None and str(vda.get('last_node_id') or '').strip().casefold()
                              == self.config.charge_cp.strip().casefold())
            if at_cp_node and vda.get('driving') is not False:
                self._set_decision_reason('VDA 충전 CP · 실제 정지 확인 대기 · LM 이동/재도킹 금지')
                return
            if at_cp_node and not at_cp:
                self._set_decision_reason('VDA 충전 CP · 위치 재확인 대기 · LM 이동/재도킹 금지')
                return

        if await low_soc_cp_retry.tick(self, at_cp=at_cp):
            return

        if await self._tick_emc_cp_charge(at_cp):
            return

        if self._dock_charge_verified:
            await self._update_docked_signal(at_cp=at_cp,task_status=task_status,charging=charging)
            await self._tick_auto_camera_charge()
            return

        if await self._tick_cp_charge_if_ready():
            await self._update_docked_signal(
                at_cp=at_cp, task_status=task_status,
                charging=bool(getattr(self.client, "_charging", False)))
            return

        if self.config.mode == "dock_charge":
            # The camera must finish alignment before the CP-map position can
            # assert DO5. No CP proximity shortcut during active approach.
            recover_cp_signal = (at_cp and self._robot_stopped()
                                 and not getattr(self.client, "_dock_charge_in_progress", False))
            if recover_cp_signal or charging or self._dock_latched or (
                self._manual_dock_charge_signal_armed
                and bool(getattr(self.client, "_dock_charge_camera_aligned", False))
            ):
                await self._update_docked_signal(
                    at_cp=at_cp, task_status=task_status, charging=charging
                )
            elif self._dock_signal_state is True:
                self._set_dock_reason("DO5 OFF: camera dock not confirmed by charging=true")
                await self._set_do(self.config.docked_signal_do, False, dock_signal=True)
            await self._tick_auto_camera_charge()
            return
        if bool(getattr(self.client, "_dock_charge_in_progress", False)):
            # A manual dock_charge action owns motion; classic CP policy must not
            # start a second navigation while camera alignment is active.
            if charging or self._dock_latched:
                await self._update_docked_signal(
                    at_cp=at_cp, task_status=task_status, charging=charging
                )
            self._set_decision_reason("dock_charge 액션 실행 중 · 기존 CP 자동이동 보류")
            return

        await self._perform_auto_post_push_if_ready(at_cp=at_cp, task_status=task_status)
        await self._update_docked_signal(
            at_cp=at_cp, task_status=task_status, charging=charging
        )

        if not bool(getattr(self.client, "_battery_known", False)):
            self._set_decision_reason("대기: 배터리 SOC 수신 전")
            return
        battery_raw = getattr(self.client, "_battery", None)
        if battery_raw is None:
            self._set_decision_reason("대기: 배터리 SOC 값이 없습니다")
            return
        battery = float(battery_raw)

        if not at_cp:
            # Preserve arrival provenance while our own CP navigation is still in
            # flight; otherwise the post-push would never know this was an
            # auto-charge arrival.  Reset only after that move is no longer active.
            if not self._move_requested:
                self._arrived_via_auto_move = False
                self._post_push_pending = False
                self._post_push_target = ""
                self._post_push_source = ""
                self._post_push_done = False
                self._post_push_attempted = False
                self._post_push_error = ""
            if self._move_requested and task_status in self.TERMINAL_ERROR_STATES:
                self._move_requested = False
                self._post_push_pending = False
                self._post_push_target = ""
                self._post_push_source = ""
                self._post_push_done = False
                self._post_push_attempted = False
                self._post_push_error = ""
                self._next_move_retry_at = time.monotonic() + self.config.reconnect_delay_sec
                print(
                    "[SEER AUTO CHARGE] CP move failed/canceled; "
                    f"retry in {self.config.reconnect_delay_sec:.1f}s"
                )

        # Auto-charge threshold state machine:
        #   SOC <= Low -> may arm/start/retry an automatic CP navigation
        #   Low < SOC < High -> never issue a NEW CP navigation/retry
        #   an already in-flight CP navigation may finish through this band
        #   once physically docked, charging may continue until SOC >= High
        #   SOC >= High -> end automatic cycle and turn Charge DO off
        if battery >= self.config.high_soc:
            await self._finish_high_soc_charge()
            self._auto_cycle_active = False
            self._move_requested = False
            self._arrived_via_auto_move = False
            self._next_move_retry_at = 0.0
            return

        if not self._auto_cycle_active:
            if battery <= self.config.low_soc:
                self._auto_cycle_active = True
                self._set_decision_reason(
                    f"자동충전 시작: SOC {battery:.1f}% <= Low {self.config.low_soc:.1f}%"
                )
            else:
                # Low < SOC < High: automatic navigation/charging is not started
                # unless a cycle had already been armed below Low.  Clear only
                # stale supervisor bookkeeping; never issue a CP move here.
                self._move_requested = False
                self._arrived_via_auto_move = False
                self._next_move_retry_at = 0.0
                self._set_decision_reason(
                    f"자동충전 비동작: Low {self.config.low_soc:.1f}% < SOC {battery:.1f}% < High {self.config.high_soc:.1f}%"
                )
                return

        physically_docked = bool(at_cp or self._dock_latched)
        if physically_docked:
            self._set_decision_reason(
                f"충전 위치 확인: 자동충전 사이클 · SOC {battery:.1f}% · CP {self.config.charge_cp}"
            )
            await self._check_classic_cp_charge()
            self._move_requested = False
            return

        # A fresh process may not yet have current_station/task history even
        # though the AMR is physically parked on the charger.  If localization
        # is already inside the release window and the robot is stationary, give
        # the DO5 recovery confirmations time to latch instead of commanding a
        # redundant Path Navigation to the same CP.
        pose_error = self._dock_pose_error()
        if pose_error is not None and not self._moving_away_from_cp(task_status):
            pos_mm, angle_deg = pose_error
            if (
                pos_mm <= self.config.dock_release_position_tolerance_mm
                and angle_deg <= self.config.dock_release_angle_tolerance_deg
            ):
                self._set_decision_reason(
                    f"대기: {self.config.charge_cp} 근처 도킹 복원 확인 중 "
                    f"({pos_mm:.1f} mm / {angle_deg:.3f} deg)"
                )
                return

        # A previous automatic move is already in flight.  Do not interrupt it
        # merely because SOC recovered into the Low..High band.
        if self._move_requested:
            self._set_decision_reason(
                f"충전 이동 진행 중: Path Nav -> {self.config.charge_cp}"
            )
            return

        # Only SOC <= Low may create a new CP navigation command or
        # retry.  This intentionally breaks a stale auto-cycle latch after a
        # blocked/failed/canceled attempt once SOC has recovered into the band.
        # SQL amr_move is unrelated to this rule; Auto Charge uses its own SOC
        # policy and only yields while an actual external move override is active.
        if battery > self.config.low_soc:
            self._auto_cycle_active = False
            self._next_move_retry_at = 0.0
            self._arrived_via_auto_move = False
            self._last_wait_reason = ""
            self._set_decision_reason(
                f"자동충전 새 이동/재시도 금지: Low {self.config.low_soc:.1f}% < "
                f"SOC {battery:.1f}% < High {self.config.high_soc:.1f}% · "
                f"Path Nav -> {self.config.charge_cp} 전송 안 함"
            )
            return

        # Failed/Canceled are terminal controller states, but some SEER status
        # caches keep 5/6 latched for a short time after the task is already
        # finished.  Previously those stale values blocked low-SOC charging
        # forever because only 0/4 were considered idle.  Debounce terminal
        # states for a configurable timeout, then permit a fresh CP Path Nav.
        now = time.monotonic()
        if task_status in self.TERMINAL_ERROR_STATES:
            if self._terminal_status_value != task_status or self._terminal_status_since is None:
                self._terminal_status_value = task_status
                self._terminal_status_since = now
            elapsed = max(0.0, now - self._terminal_status_since)
            timeout = max(0.0, float(self.config.terminal_status_timeout_sec))
            label = "Failed" if task_status == 5 else "Canceled"
            if elapsed < timeout:
                self._set_decision_reason(
                    f"충전 이동 대기: Task {task_status}({label}) 종료 상태 안정화 "
                    f"{elapsed:.1f}/{timeout:.1f}초"
                )
                return
            self._set_decision_reason(
                f"Task {task_status}({label}) 종료 상태 Timeout {timeout:.1f}초 통과 · "
                f"충전 이동 재개 -> {self.config.charge_cp}"
            )
        else:
            self._terminal_status_since = None
            self._terminal_status_value = None

        # Never interrupt a genuinely active user/FMS task.  Waiting/Driving/
        # Paused still wait for an explicit terminal/idle state.
        if task_status not in self.IDLE_TASK_STATES and task_status not in self.TERMINAL_ERROR_STATES:
            reason = f"task_status={task_status}"
            self._set_decision_reason(
                f"충전 이동 대기: 자동충전 사이클 · SOC {battery:.1f}%지만 "
                f"현재 Task 상태가 {task_status}라 완료를 기다립니다"
            )
            if reason != self._last_wait_reason:
                print(f"[SEER AUTO CHARGE] low SOC {battery:.1f}% waiting for idle ({reason})")
                self._last_wait_reason = reason
            return
        self._last_wait_reason = ""

        if now < self._next_move_retry_at:
            remaining = max(0.0, self._next_move_retry_at - now)
            self._set_decision_reason(f"충전 이동 재시도 대기: {remaining:.1f}초")
            return
        if bool(getattr(self.client, "_emergency", False)):
            self._set_decision_reason("충전 이동 대기: Emergency 상태")
            return
        if bool(getattr(self.client, "_blocked", False)):
            self._set_decision_reason("충전 이동 대기: AMR Blocked 상태")
            return

        self._set_decision_reason(
            f"충전 이동 명령 전송: 자동충전 사이클 · SOC {battery:.1f}% · Path Nav -> {self.config.charge_cp}"
        )
        print(
            f"[SEER AUTO CHARGE] 자동충전 사이클: SOC {battery:.1f}%: "
            f"Path Nav -> {self.config.charge_cp}"
        )
        self._post_push_done = False
        self._post_push_attempted = False
        self._post_push_error = ""
        if self.config.post_push_enabled:
            self.arm_post_push(self.config.charge_cp, source="auto-charge")
        else:
            self._post_push_pending = False
            self._post_push_target = ""
            self._post_push_source = ""
        try:
            await self.client.navigation.goto_station(self.config.charge_cp)
        except Exception as exc:
            self._set_decision_reason(
                f"충전 이동 명령 실패: {type(exc).__name__}: {exc}"
            )
            raise
        self._move_requested = True
        self._arrived_via_auto_move = True
        self._set_decision_reason(
            f"충전 이동 명령 수락: Path Nav -> {self.config.charge_cp}"
        )
