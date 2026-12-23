"""JiBot-compatible asynchronous client for SEER (Robokit) AMRs."""

from __future__ import annotations

import asyncio
import math
import os
import time
from pathlib import Path
from typing import TYPE_CHECKING, Any, Callable, Dict, Mapping, Optional, Sequence

# ``run_adapter.py``/``manual_test.py`` add the sibling contract ``src`` path,
# and editable installs expose it normally. Pylance cannot infer that runtime
# path bootstrap when the whole repository is opened without installation.
from amr_client_contract import (  # pyright: ignore[reportMissingImports]
    SupportsManualDrive,
    SupportsRelocation,
    SupportsSimulation,
    SupportsTelemetryInjection,
)

from .auto_charge import AutoChargeConfig, SeerAutoChargeService
from .commands import COMMAND_CATALOG
from .connection import SeerPortConnection
from .control import SeerControlService
from .diagnostics import validate_runtime_settings
from .drive_limits import ManualDriveLimits
from .io import SeerIOService
from .map_view import write_map_cache
from .navigation import SeerNavigationService
from .protocol import PROTOCOL_VERSION, ApiNumber, ApiPort
from .recorder import recorder_from_env
from .status import SeerStatusService
from .motor_recovery import SeerMotorRecovery

DEFAULT_PORTS = (
    ApiPort.STATE,
    ApiPort.CONTROL,
    ApiPort.TASK,
    ApiPort.CONFIG,
    ApiPort.OTHER,
)


class SeerClient(
    SupportsSimulation,
    SupportsManualDrive,
    SupportsRelocation,
    SupportsTelemetryInjection,
):
    """SEER client with the method/state surface used by the JiBot adaptor.

    Communication is split by function into ``status``, ``navigation``,
    ``control`` and ``io`` services. Public methods delegate to those services so
    existing JiBot-style simulator callers can keep using one client object.
    """

    # Newer shared Adapter releases inspect these JIBOT class catalogs while
    # classifying arbitrary VDA5050 actions. SEER intentionally exposes no raw
    # JIBOT command passthrough; empty catalogs keep that probe safe.
    COMMAND_SPECS: Mapping[str, Any] = {}
    COMMAND_METHODS: Mapping[str, str] = {}

    def __init__(
        self,
        robot_ip: str,
        *,
        ports: Sequence[ApiPort] = DEFAULT_PORTS,
        port_map: Optional[Mapping[Any, int]] = None,
        motor_names: Sequence[str] = (),
        config: Any = None,
        recorder: Any = None,
        command_timeout: float = 3.0,
        recv_chunk_bytes: int = 1024,
        status_poll_interval_sec: float = 0.2,
        status_log_interval_sec: float = 5.0,
        battery_log_interval_sec: float = 30.0,
        allow_legacy_echo_response: bool = True,
        protocol_version: int = PROTOCOL_VERSION,
        min_request_interval_sec: float = 0.0,
        is_simulator: bool = False,
        adapter_position_unit: str = "m",
        adapter_orientation_unit: str = "rad",
    ) -> None:
        self.vendor_name = "SEER"
        self.robot_ip = robot_ip
        self.command_timeout = float(command_timeout)
        self.recv_chunk_bytes = int(recv_chunk_bytes)
        self.status_poll_interval_sec = float(status_poll_interval_sec)
        self.status_log_interval_sec = float(status_log_interval_sec)
        self.battery_log_interval_sec = float(battery_log_interval_sec)
        self.allow_legacy_echo_response = bool(allow_legacy_echo_response)
        self.protocol_version = int(protocol_version)
        self.min_request_interval_sec = max(0.0, float(min_request_interval_sec))
        self.navigation_timeout_sec = float(
            os.getenv("SEER_NAVIGATION_TIMEOUT_SEC", "300") or "300"
        )
        if not math.isfinite(self.navigation_timeout_sec) or self.navigation_timeout_sec <= 0:
            raise ValueError("SEER_NAVIGATION_TIMEOUT_SEC must be positive")
        self.adapter_position_unit = str(adapter_position_unit).strip().lower()
        self.adapter_orientation_unit = str(adapter_orientation_unit).strip().lower()
        if self.adapter_position_unit not in {"m", "cm", "mm"}:
            raise ValueError(
                "adapter_position_unit must be one of: m, cm, mm"
            )
        if self.adapter_orientation_unit not in {"rad", "deg"}:
            raise ValueError(
                "adapter_orientation_unit must be one of: rad, deg"
            )
        self.config = config
        self.recorder = recorder or recorder_from_env(metadata={"robot_ip": robot_ip})

        self._port_ids = tuple(ApiPort(port) for port in ports)
        self._port_map: Dict[ApiPort, int] = {}
        for key, value in dict(port_map or {}).items():
            port_key = ApiPort[key] if isinstance(key, str) else ApiPort(key)
            self._port_map[port_key] = int(value)
        self._ports: Dict[ApiPort, SeerPortConnection] = {}

        # JiBot-compatible cache read directly by the existing adaptor.
        self._x = 0.0
        self._y = 0.0
        self._th = 0.0
        # False until a real STATUS_LOC sample supplies x/y/angle.  The
        # auto-charge supervisor uses this to avoid treating the constructor
        # defaults (0, 0, 0) as a real CP pose during process startup.
        self._location_known = False
        self._battery: Optional[float] = None
        self._battery_known = False
        self._battery_last_accepted_at = 0.0
        self._status = "Stopped"
        self._mode = "auto"
        self._station = ""
        self._charging = False
        self._charging_status_seq = 0
        self._charging_last_true_seq = 0
        self._charging_status_at = 0.0
        self._dock_charge_status: Dict[str, Any] = {}
        self._motor_flag = True
        # Provenance matters on real SEER firmware: STATUS 1100 ``electric``
        # is not consistently equivalent to an explicit drive-motor enable flag.
        self._motor_flag_source = "default"
        self._electric_state: Optional[bool] = None
        self._localization_score = 0.0

        self._vx = 0.0
        self._vy = 0.0
        self._w = 0.0
        self._speed = 0.0
        self._emergency = False
        self._soft_emergency = False
        # SEER can pause an active task while software emergency is asserted
        # and resume it when the switch is released.  Keep a local safety
        # latch so release is allowed only after TASK_CANCEL was accepted.
        self._emergency_cancel_confirmed = False
        self._physical_emergency = False
        self._driver_emergency = False
        self._brake = False
        self._blocked = False
        self._block_reason = ""
        self._task_status: Optional[int] = None
        self._target_id = ""
        self._controller_task_id = ""
        self._pending_station = ""
        self._current_map = ""
        self._available_maps = []
        self._robot_model = ""
        self._robot_model_loaded = False
        self._robot_model_query_error = ""
        self._jack_supported = None
        self._jack_model_enabled = None
        self._jack_runtime_enabled = None
        self._jack_capability_reason = "Jack 지원 여부 확인 중"
        self._map_nodes: Dict[str, Any] = {}
        # ZIP (5)'s adapter probes this optional JIBOT-only geometry cache.
        # Keep an empty compatibility surface; SEER uses heading/order nodes.
        self._map_path_points: Dict[str, Any] = {}
        self._map_raw: Mapping[str, Any] = {}
        self._battery_voltage: Optional[float] = None
        self._battery_current: Optional[float] = None
        self._robot_safety: Dict[str, Any] = {}
        self._robot_safety_last_update = 0.0
        self._bms_last_update = 0.0

        self._poll_task: Optional[asyncio.Task] = None
        self._map_task: Optional[asyncio.Task] = None
        self._running = False
        self.is_simulator = bool(is_simulator)
        # main.robot_info_loop can avoid issuing the same STATE queries again.
        self.handles_status_polling = True
        cache_path = str(os.getenv("SEER_MAP_CACHE_PATH", "")).strip()
        self._map_cache_path = Path(cache_path) if cache_path else None
        self._map_refresh_interval_sec = max(
            5.0, float(os.getenv("SEER_MAP_REFRESH_INTERVAL_SEC", "30"))
        )
        # Map metadata (STATE 1300) is tiny, but CONFIG 4011 returns the full
        # .smap JSON and can take much longer on a busy/wireless controller.
        # Keep map transfer timeouts/retries independent from motion commands.
        self._map_download_timeout_sec = max(
            10.0, float(os.getenv("SEER_MAP_DOWNLOAD_TIMEOUT_SEC", "30"))
        )
        self._map_download_retries = max(
            1, int(os.getenv("SEER_MAP_DOWNLOAD_RETRIES", "3"))
        )
        self._io_poll_interval_sec = max(
            0.5, float(os.getenv("SEER_IO_POLL_INTERVAL_SEC", "1.0"))
        )
        self._next_io_poll_at = 0.0
        self.manual_drive_limits = ManualDriveLimits.from_env()
        self.startup_diagnostics = validate_runtime_settings(
            port_map=self._port_map,
            protocol_version=self.protocol_version,
            command_timeout=self.command_timeout,
            recv_chunk_bytes=self.recv_chunk_bytes,
            status_poll_interval_sec=self.status_poll_interval_sec,
            min_request_interval_sec=self.min_request_interval_sec,
            navigation_timeout_sec=self.navigation_timeout_sec,
            motor_names=motor_names,
            manual_drive_limits=self.manual_drive_limits,
        )
        for warning in self.startup_diagnostics.warnings:
            print(f"[SEER CONFIG WARNING] {warning}")

        # Function-specific classes requested for maintainability.
        self.status_service = SeerStatusService(self)
        self.navigation = SeerNavigationService(self)
        self.control = SeerControlService(self)
        self.io = SeerIOService(self, motor_names=motor_names)
        self.auto_charge = SeerAutoChargeService(self, AutoChargeConfig.from_env())
        self._motor_recovery_epoch = 0
        self._motor_fault_present = False
        self._walk_motor_names = ()
        self.motor_recovery = SeerMotorRecovery(self)

    # ------------------------------------------------------------------
    # Unit boundary
    # ------------------------------------------------------------------
    def position_to_native(self, value: float) -> float:
        """Convert an adapter position/distance value to SEER metres."""

        factor = {"m": 1.0, "cm": 0.01, "mm": 0.001}[self.adapter_position_unit]
        return float(value) * factor

    def position_from_native(self, value: float) -> float:
        """Convert SEER metres to the position unit advertised by the adapter."""

        factor = {"m": 1.0, "cm": 0.01, "mm": 0.001}[self.adapter_position_unit]
        return float(value) / factor

    def angle_to_native(self, value: float) -> float:
        """Convert an adapter heading/angular-rate value to SEER radians."""

        numeric = float(value)
        return math.radians(numeric) if self.adapter_orientation_unit == "deg" else numeric

    def angle_from_native(self, value: float) -> float:
        """Convert SEER radians to the orientation unit advertised by the adapter."""

        numeric = float(value)
        return math.degrees(numeric) if self.adapter_orientation_unit == "deg" else numeric

    # ------------------------------------------------------------------
    # Connection lifecycle
    # ------------------------------------------------------------------
    async def connect_socket(self) -> None:
        if self.is_connected():
            return
        await self._teardown_ports()
        try:
            for port_id in self._port_ids:
                self._ports[port_id] = await self._open_port(port_id)
        except Exception:
            await self._teardown_ports()
            raise
        self._running = True
        if ApiPort.STATE in self._ports:
            # robot.model is a dedicated STATE API (1500), not a field in 1100.
            # Resolve it once on connection so Jack capability is known before
            # the operator can press a hardware-action button.  Failure is
            # non-fatal and the status loop retries later.
            await self.status_service.get_robot_model()
            self._poll_task = asyncio.create_task(
                self._poll_loop(), name="seer-status-poll"
            )
            self.motor_recovery.start()
            self.auto_charge.start()
        if ApiPort.CONFIG in self._ports:
            self._map_task = asyncio.create_task(
                self._map_cache_loop(), name="seer-map-cache"
            )

    async def _open_port(self, port_id: ApiPort) -> SeerPortConnection:
        tcp_port = self._port_map.get(port_id, int(port_id))
        conn = SeerPortConnection(
            self.robot_ip,
            tcp_port,
            command_timeout=self.command_timeout,
            recv_chunk_bytes=self.recv_chunk_bytes,
            recorder=self.recorder,
            allow_legacy_echo_response=self.allow_legacy_echo_response,
            protocol_version=self.protocol_version,
            min_request_interval_sec=self.min_request_interval_sec,
            connect_timeout_sec=max(.1, float(self.command_timeout)) if port_id == ApiPort.STATE else None,
        )
        await conn.connect()
        return conn

    async def connect(self) -> None:
        """SEER requires no post-socket login; retained for JiBot parity."""

        return None

    async def _teardown_ports(self) -> None:
        self._running = False
        await self.motor_recovery.close()
        await self.auto_charge.stop()
        background_tasks = tuple(
            task for task in (self._poll_task, self._map_task) if task is not None
        )
        for task in background_tasks:
            task.cancel()
        for task in background_tasks:
            try:
                await task
            except asyncio.CancelledError:
                pass
        self._poll_task = None
        self._map_task = None
        for conn in list(self._ports.values()):
            await conn.disconnect()
        self._ports.clear()

    async def disconnect(self) -> None:
        await self._teardown_ports()
        if self.recorder is not None:
            self.recorder.close()

    async def reconnect(self) -> None:
        # The shared Adapter invokes reconnect when STATE is silent. Reuse its
        # serialized STATE request path while this client is running: a full
        # teardown cancels charge/dock tasks and can drop the docked signal.
        # This probe does not replay motion, touch DO5, or reset ownership.
        if self._running and self._ports.get(ApiPort.STATE) is not None:
            await self.status_service.poll_once()
            if not self.is_connected():
                raise ConnectionError('STATE recovery: no current connection')
            if self._poll_task is None or self._poll_task.done():
                self._poll_task = asyncio.create_task(self._poll_loop(), name='seer-status-poll')
            return
        await self._teardown_ports()
        await self.connect_socket()
        await self.connect()

    def is_connected(self) -> bool:
        """Return vehicle-link health from the STATE channel only.

        SEER exposes independent TCP ports for state, motion, task, config and
        auxiliary commands.  A temporary CONFIG/TASK socket reconnect must not
        make the shared Adapter declare the whole vehicle link lost while the
        STATE stream is still healthy.  Non-state ports reconnect on demand in
        :class:`SeerPortConnection`.
        """

        state = self._ports.get(ApiPort.STATE)
        if state is not None:
            return bool(self._running and state.is_connected())
        return bool(
            self._running
            and self._ports
            and any(conn.is_connected() for conn in self._ports.values())
        )

    def seconds_since_last_rx(self) -> float:
        """Compatibility view: age of the vehicle STATE channel."""

        state = self._ports.get(ApiPort.STATE)
        if state is not None:
            return state.seconds_since_last_rx()
        if not self._ports:
            return float("inf")
        return min(conn.seconds_since_last_rx() for conn in self._ports.values())

    def critical_reconnect_count(self) -> int:
        """Return reconnects that can affect the currently executing block.

        CONFIG is intentionally excluded because a background map refresh may
        reconnect independently and should not stop a running Recipe.
        """

        critical = (ApiPort.STATE, ApiPort.CONTROL, ApiPort.TASK, ApiPort.OTHER)
        return sum(
            int(getattr(self._ports.get(port_id), "_reconnect_count", 0) or 0)
            for port_id in critical
            if self._ports.get(port_id) is not None
        )

    def seconds_since_last_rx_by_port(self) -> Dict[str, float]:
        return {
            port_id.name: conn.seconds_since_last_rx()
            for port_id, conn in self._ports.items()
        }

    def port_health(self, *, stale_after: Optional[float] = None) -> Dict[str, Any]:
        """Return health for each of SEER's logical API ports."""

        threshold = (
            max(self.command_timeout * 2.0, self.status_poll_interval_sec * 5.0)
            if stale_after is None
            else float(stale_after)
        )
        return {
            port_id.name: conn.health_snapshot(
                stale_after=threshold if port_id == ApiPort.STATE else None
            )
            for port_id, conn in self._ports.items()
        }

    def connection_health(self, *, stale_after: Optional[float] = None) -> Dict[str, Any]:
        """Aggregate multi-port health without hiding partial failures."""

        ports = self.port_health(stale_after=stale_after)
        state = ports.get(ApiPort.STATE.name)
        if not ports or state is None or not state["connected"] or state["stale"]:
            overall = "OFFLINE"
        elif any(not item["connected"] for item in ports.values()):
            overall = "DEGRADED"
        else:
            overall = "ONLINE"
        return {"state": overall, "ports": ports}

    def is_rx_stale(self, timeout: float) -> bool:
        return bool(
            self._running
            and timeout > 0
            and self.seconds_since_last_rx() > float(timeout)
        )

    # ------------------------------------------------------------------
    # Catalog dispatch
    # ------------------------------------------------------------------
    async def send_command(
        self, command: str, *, timeout: Optional[float] = None, **body: Any
    ) -> Any:
        spec = COMMAND_CATALOG.get(command)
        if spec is None:
            raise ValueError(f"Unsupported SEER command: {command}")
        self.validate_command_params(command, body)
        recovery = getattr(self, 'motor_recovery', None)
        if recovery is not None and (command in ('stop', 'cancel_task', 'pause_task', 'set_soft_emergency', 'set_motor', 'clear_motor_fault')
                or (command == 'motion' and all(float(body.get(key, 0.) or 0.) == 0.
                                                for key in ('vx', 'vy', 'w')))):
            recovery.external_stop()
        protected_motion = command in {
            'goto_station', 'goto_pose', 'goto_route', 'free_nav',
            'translate', 'turn', 'resume_task',
        } or (command == 'motion' and any(float(body.get(key, 0.) or 0.) != 0.
                                           for key in ('vx', 'vy', 'w')))
        motor_enable = command == 'set_motor' and body.get('enable') is True
        motor_reset = command == 'clear_motor_fault'
        request_recovery_epoch = int(getattr(self,'_motor_recovery_epoch',0))
        request_operator_serial = getattr(recovery, 'operator_stop_serial', None)
        def motor_recovery_veto():
            active = bool(recovery is not None and recovery.active)
            if protected_motion and (active or getattr(self, '_motor_fault_present', False)
                                     or getattr(self, '_motor_recovery_hold', False)
                                     or int(getattr(self,'_motor_recovery_epoch',0)) != request_recovery_epoch):
                return True
            return bool((motor_enable or motor_reset) and active and not recovery.owns_current_task())
        if motor_recovery_veto():
            raise RuntimeError('MOTOR_RECOVERY_HOLD: 52135 모터 오류/복구 중 이동·외부 모터 활성화 차단')
        owned_task_motion = command in {
            'goto_station', 'goto_pose', 'goto_route', 'free_nav',
            'translate', 'turn', 'resume_task',
        }
        if owned_task_motion:
            from .mode3_output_guard import mode3_output_owned
            def motion_owned():
                return (mode3_output_owned(self)
                        or bool(getattr(self, '_mode3_camera_motion_owned', False)))
            if motion_owned():
                raise RuntimeError('MODE3_OUTPUT_OWNED: 카메라3 도킹/정리 중 외부 이동 송신 차단')
        if protected_motion:
            from .postdock_motion import before_motion
            await before_motion(self,command,body)
        if command=='set_soft_emergency' and recovery is not None and recovery.owns_current_task() and isinstance(getattr(self,'_motor_soft_pulse',None),dict):
            from .motor_soft_pulse import write_allowed
            def before_pulse_send():
                return None if write_allowed(self,body['status']) else {'ret_code':0,'pulse_blocked':True}
            conn=self._ports.get(spec.port)
            if conn is None:raise ConnectionError('soft stop OTHER port unavailable')
            response=await conn.request(spec.api,body,timeout=self.command_timeout if timeout is None else timeout,before_send=before_pulse_send)
            if isinstance(response,Mapping) and response.get('pulse_blocked'):
                raise RuntimeError('PULSE_ESTOP_OWNERSHIP_LOST: 최종 송신 전 사용자/물리정지 또는 해제 허가 만료')
            return response
        if command == 'set_do':
            if recovery is not None:
                ignored = recovery.outputs.suppress(body)
                if ignored is not None:
                    return ignored
            from .mode3_output_guard import is_do2_off_request, is_do2_on_request, should_block_do2_off, ignored_do2_off_response
            if is_do2_off_request(body) and should_block_do2_off(self):
                return ignored_do2_off_response(self, source='client.send_command/set_do')
        conn = self._ports.get(spec.port)
        if conn is None:
            raise ConnectionError(
                f"SEER port {spec.port.name} ({int(spec.port)}) not connected"
            )
        resolved = self.command_timeout if timeout is None else timeout
        if owned_task_motion:
            def before_motion_send():
                if motor_recovery_veto():
                    return {'ret_code': 0, 'motor_recovery_blocked': True}
                if motion_owned():
                    return {'ret_code': 0, 'mode3_motion_blocked': True}
                return None
            response = await conn.request(spec.api, body, timeout=resolved, before_send=before_motion_send)
            # Raise outside the connection: a preflight veto did not corrupt
            # its stream and must not cause a reconnect or cached Driving state.
            if isinstance(response, Mapping) and response.get('mode3_motion_blocked') is True:
                raise RuntimeError('MODE3_OUTPUT_OWNED: 카메라3 도킹/정리 중 대기 이동 송신 차단')
            if isinstance(response, Mapping) and response.get('motor_recovery_blocked') is True:
                raise RuntimeError('MOTOR_RECOVERY_HOLD: 대기 중이던 이동 송신 차단')
            return response
        if protected_motion or motor_enable or motor_reset:
            def before_motor_send():
                if recovery is not None and recovery.active:
                    recovery.refresh_settings(force=True)
                if motor_recovery_veto():
                    return {'ret_code': 0, 'motor_recovery_blocked': True}
                if (motor_enable or motor_reset) and recovery is not None and recovery.active and (
                        any(getattr(self,key,None) is not False for key in ('_physical_emergency','_soft_emergency'))
                        or (getattr(self,'_driver_emergency',None) is not False
                            and not recovery.driver_reset_allowed(body.get('motor_name')))):
                    recovery.abort_requested = True  # Safety intervention cancels this incident's retries.
                    return {'ret_code': 0, 'motor_recovery_blocked': True}
                if (motor_enable or motor_reset) and recovery is not None and recovery.active and recovery.abort_requested:
                    return {'ret_code': 0, 'motor_recovery_blocked': True}
                return None
            response = await conn.request(spec.api, body, timeout=resolved, before_send=before_motor_send)
            if isinstance(response, Mapping) and response.get('motor_recovery_blocked') is True:
                raise RuntimeError('MOTOR_RECOVERY_HOLD: 최종 송신 전 이동/활성화 차단')
            return response
        if command == 'set_do':
            manager = getattr(self, 'auto_charge', None)
            # Keep the origin of a queued positive write even if STOP clears the session before send.
            queued_after_dock = bool(getattr(manager, '_dock_charge_verified', False)
                                     and not getattr(self, '_dock_charge_in_progress', False))

            def before_send():
                if is_do2_on_request(body) and manager is not None:
                    docking = getattr(self, '_dock_charge_in_progress', False)
                    departing = (getattr(manager, '_external_departure_override', False)
                                 or getattr(manager, '_charger_cp_departure_requested', False))
                    completed = getattr(manager, '_dock_charge_verified', False)
                    if queued_after_dock or (not docking and (completed or departing)):
                        from .postdock_motion import charge_rearm_block_reason
                        reason = charge_rearm_block_reason(manager)
                        if not reason and queued_after_dock and (not completed or docking):
                            reason = '요청한 도킹 충전 세션 종료 또는 새 도킹 시작'
                        if reason:
                            return dict(ret_code=0, ignored=True, reason='POST_DOCK_DO2_ON_HELD',
                                        err_msg='DO2 ON 전송 보류 · ' + reason)
                if recovery is not None:
                    stale_output = (request_recovery_epoch != int(getattr(self, '_motor_recovery_epoch', 0))
                                    and request_operator_serial == recovery.operator_stop_serial)
                    ignored = recovery.outputs.suppress(body, stale=stale_output)
                    if ignored is not None:
                        return ignored
                    # Output restoration never bypasses a newly received stop.
                    if recovery.outputs.restoring and recovery.owns_current_task() and (not recovery.outputs.allowed()
                            or getattr(self,'_driver_emergency',None) is not False):
                        return {'ret_code': 1, 'err_msg': 'MOTOR_RECOVERY_IO_STOP: 출력 복구 송신 직전 정지'}
                if is_do2_off_request(body) and should_block_do2_off(self):
                    return ignored_do2_off_response(self, source='client.set_do/wire-preflight')
                return None
            response=await conn.request(spec.api, body, timeout=resolved, before_send=before_send)
            if (is_do2_off_request(body) and isinstance(response,Mapping)
                    and response.get('ret_code')==0 and not response.get('ignored')):
                manager=getattr(self,'auto_charge',None)
                previous=getattr(manager,'last_charge_off',{}) or {}
                if callable(getattr(manager,'record_charge_off',None)) and time.time()-float(previous.get('requested_at',0.))>2.:
                    stage=(getattr(self,'_motor_recovery_status',{}) or {}).get('state','')
                    manager.record_charge_off('DO2_OFF_COMMAND',f'DO2 OFF 명령 수락 · 모터복구 상태 {stage or "없음"}')
            return response
        return await conn.request(spec.api, body, timeout=resolved)

    def validate_command_params(
        self, command: str, params: Mapping[str, Any]
    ) -> None:
        spec = COMMAND_CATALOG.get(command)
        if spec is None:
            raise ValueError(f"Unsupported SEER command: {command}")
        required = set(spec.required)
        allowed = required | set(spec.optional)
        given = set(params)
        missing = sorted(required - given)
        unknown = sorted(given - allowed)
        if missing:
            raise ValueError(f"{command} missing required params: {', '.join(missing)}")
        if unknown:
            raise ValueError(f"{command} got unknown params: {', '.join(unknown)}")

    def get_available_commands(self) -> list[str]:
        return sorted(COMMAND_CATALOG)

    def get_available_functions(self) -> list[str]:
        return sorted({spec.method for spec in COMMAND_CATALOG.values()})

    def get_command_spec(self, command: str) -> Any:
        return COMMAND_CATALOG.get(command)

    # ------------------------------------------------------------------
    # JiBot-compatible high-level methods
    # ------------------------------------------------------------------
    async def get_robot_info(self, interval_ms: float = -1) -> Mapping[str, Any]:
        del interval_ms
        return await self.status_service.get_robot_info()

    async def get_robot_model(self) -> Mapping[str, Any]:
        """Fetch the controller robot.model through SEER status API 1500."""
        return await self.status_service.get_robot_model()

    async def get_localization_info(
        self, interval_ms: float = -1
    ) -> Mapping[str, Any]:
        del interval_ms
        return await self.status_service.get_location()

    async def get_battery_info(
        self, interval_ms: float = -1, timeout: float = 1.0
    ) -> Mapping[str, Any]:
        del interval_ms
        response = await self.send_command("query_battery", timeout=timeout)
        if isinstance(response, Mapping):
            self._process_status(ApiNumber.STATUS_BATTERY, response)
            return response
        return {}

    async def get_motor_state(self, interval_ms: float = -1) -> Optional[bool]:
        del interval_ms
        return await self.status_service.get_motor_state()

    async def goto_point(self, point: str, strict: bool = False) -> None:
        del strict
        await self.navigation.goto_station(point)

    async def path_navigation(
        self,
        target_id: str,
        *,
        source_id: str | None = None,
        task_id: str = "",
    ) -> None:
        """Run API 3051 to a named target; omit source for controller auto-routing."""

        await self.navigation.goto_station(
            target_id,
            source_id=source_id,
            task_id=task_id,
        )

    async def path_navigation_route(
        self,
        route_points: Sequence[str],
        *,
        task_id: str = "",
    ) -> None:
        """Send a complete selected route in one SEER API 3066 request."""

        await self.navigation.goto_route(route_points, task_id=task_id)

    async def wait_navigation_terminal(
        self,
        *,
        expected_station: str = "",
        expected_pose: Optional[Sequence[float]] = None,
        timeout_sec: Optional[float] = None,
        cancel_on_timeout: bool = False,
    ) -> Mapping[str, Any]:
        return await self.navigation.wait_until_terminal(
            timeout_sec=(
                self.navigation_timeout_sec if timeout_sec is None else float(timeout_sec)
            ),
            expected_station=expected_station,
            expected_pose=expected_pose,
            cancel_on_timeout=cancel_on_timeout,
        )

    async def goto_xyz(
        self, x: float, y: float, z: float, strict: bool = False
    ) -> None:
        del strict
        await self.navigation.goto_pose(x, y, z)

    async def goto_node_position(
        self,
        node_id: str,
        x: float,
        y: float,
        theta: float,
        strict: bool = False,
    ) -> None:
        del strict
        await self.navigation.goto_pose(x, y, theta, station_id=str(node_id))

    async def stop_motion(self) -> None:
        await self.control.stop()

    async def move_distance(
        self, distance: float, speed: float, **kwargs: Any
    ) -> None:
        await self.navigation.translate(distance, speed, **kwargs)

    async def move_straight_mm(
        self, distance_mm: float, speed_mps: float
    ) -> Mapping[str, float]:
        """Open-loop straight push using SEER API 2010 motion control.

        ``distance_mm`` is converted to a finite velocity duration, matching the
        legacy ``seer_commu.motion_control(vx, duration)`` behaviour.  This is
        intended for the final few millimetres after a normal CP Path Nav.
        Navigation obstacle-distance gating is not consulted, but the software
        emergency-stop state is still honoured by callers and the controller's
        own hard safety chain remains authoritative.  Because this is time-based
        open-loop motion, the physical travel distance is approximate and should
        be validated on the real AMR.
        """

        distance = float(distance_mm)
        speed = abs(float(speed_mps))
        if not math.isfinite(distance) or distance == 0.0:
            raise ValueError("SEER straight push distance_mm must be finite and non-zero")
        if abs(distance) > 200.0:
            raise ValueError("SEER straight push distance_mm must be within -200..200 mm")
        if not math.isfinite(speed) or not 0.005 <= speed <= 0.1:
            raise ValueError("SEER straight push speed_mps must be 0.005..0.1 m/s")
        limits = ManualDriveLimits.from_env().validated()
        if speed > float(limits.max_linear_mps):
            raise ValueError(
                f"SEER straight push speed exceeds configured max {limits.max_linear_mps:g} m/s"
            )

        direction = -1.0 if distance < 0.0 else 1.0
        signed_speed = direction * speed
        total_seconds = (abs(distance) / 1000.0) / speed
        remaining = total_seconds
        chunks = 0
        started = time.monotonic()
        try:
            while remaining > 1e-6:
                # API 2010 duration is limited to 5000 ms.  Use a small margin
                # so rounding never crosses the controller limit.
                chunk_seconds = min(remaining, 4.9)
                duration_ms = max(1, min(4900, int(round(chunk_seconds * 1000.0))))
                await self.control.drive_native(
                    vx_mps=signed_speed,
                    vy_mps=0.0,
                    w_rad_s=0.0,
                    duration_ms=duration_ms,
                )
                chunks += 1
                await asyncio.sleep(duration_ms / 1000.0 + 0.03)
                remaining -= duration_ms / 1000.0
        finally:
            # Explicit zero command prevents a stale velocity from surviving a
            # boundary/rounding case.  This does not cancel other navigation
            # because the function is only intended to run after CP arrival.
            try:
                await self.control.drive_native(
                    vx_mps=0.0, vy_mps=0.0, w_rad_s=0.0, duration_ms=100
                )
            except Exception:
                pass
        return {
            "distance_mm": distance,
            "speed_mps": speed,
            "duration_sec": total_seconds,
            "elapsed_sec": time.monotonic() - started,
            "chunks": float(chunks),
        }

    async def read_imu_heading_rad(self) -> float:
        """Read current SEER API 1014 relative heading; refuse missing IMU data."""
        from seer_docking.imu_fusion import parse_seer_imu_attitude

        conn = self._ports.get(ApiPort.STATE)
        if conn is None:
            raise RuntimeError("CONTACT_PUSH_IMU_UNAVAILABLE: STATE port missing")
        response = await conn.request(int(ApiNumber.STATUS_IMU), None, timeout=10.0)
        attitude = parse_seer_imu_attitude(response)
        if attitude is None:
            raise RuntimeError("CONTACT_PUSH_IMU_UNAVAILABLE: API1014 did not return yaw")
        return float(attitude.yaw_rad)

    async def move_straight_imu_mm(
        self, distance_mm: float, speed_mps: float, *, reference_yaw_rad: float,
        allow_charging: bool = False,
        before_motion: Optional[Callable[[], bool]] = None,
    ) -> Mapping[str, float]:
        """Mode-3 bounded contact movement with relative IMU heading feedback.

        Keep the heading captured BEFORE contact pushing; no heading re-anchor
        between increments. Correct minor yaw drift with low angular
        speed; stop instead of moving if the IMU is missing/implausible. This
        cannot prove a perfectly straight path without external pose feedback.
        ``distance_mm`` in the result is commanded travel, not measured travel.
        Post-contact seating permits 1..20 mm/s, with a distance cap that keeps
        each pulse within 100 ms (at most 2 mm). Its caller must verify fresh
        position feedback before completion.
        """
        distance = float(distance_mm)
        speed = abs(float(speed_mps))
        heading = float(reference_yaw_rad)
        if not all(math.isfinite(v) for v in (distance, speed, heading)):
            raise ValueError("IMU contact step, speed and heading must be finite")
        if allow_charging:
            if not 0.001 <= speed <= 0.02:
                raise ValueError("IMU contact speed for post-charge seating must be in 0.001..0.02 m/s")
            maximum_step_mm = min(2.0, speed * 100.0)
        else:
            if speed != 0.02:
                raise ValueError("IMU contact speed must be 0.02 m/s")
            maximum_step_mm = 0.5
        if not 0 < distance <= maximum_step_mm + (1e-6 if allow_charging else 0.0):
            raise ValueError(f"IMU contact step must be finite and within 0..{maximum_step_mm:g} mm")
        limits = ManualDriveLimits.from_env().validated()
        if speed > float(limits.max_linear_mps):
            raise ValueError("IMU contact speed exceeds configured linear limit")
        if bool(getattr(self, "_emergency", False)) or bool(getattr(self, "_blocked", False)):
            raise RuntimeError("CONTACT_PUSH_SAFETY_STOP: SEER emergency/BLOCKED")
        # Relative angle needs no assumption about the map/IMU north alignment.
        try:
            yaw = await self.read_imu_heading_rad()
        except TimeoutError as exc:
            raise TimeoutError(f"CONTACT_PUSH_IMU_TIMEOUT: API1014: {exc or type(exc).__name__}") from exc
        if bool(getattr(self, "_emergency", False)) or bool(getattr(self, "_blocked", False)):
            raise RuntimeError("CONTACT_PUSH_SAFETY_STOP: SEER emergency/BLOCKED after IMU read")
        if not math.isfinite(yaw):
            raise RuntimeError("CONTACT_PUSH_IMU_UNAVAILABLE: nonfinite API1014 yaw")
        # Only the bounded mode-3 post-contact seating phase opts in. Ordinary
        # contact searching still yields immediately when charging appears.
        if bool(getattr(self, "_charging", False)) and not allow_charging:
            return {"distance_mm": 0.0, "speed_mps": 0.0}
        err = (yaw - heading + math.pi) % (2.0 * math.pi) - math.pi
        if abs(err) > math.radians(2.0):
            raise RuntimeError(f"CONTACT_PUSH_IMU_DEVIATION: {math.degrees(err):+.2f} deg")
        w = 0.0 if abs(err) <= math.radians(0.05) else max(
            -math.radians(0.5), min(math.radians(0.5), -1.2 * err)
        )
        limits.validate_command(vx_mps=speed, vy_mps=0.0, angular_deg_s=math.degrees(w))
        # A camera-based endpoint must still be current after the awaited IMU
        # read. Its synchronous guard can skip this pulse or raise before any
        # positive velocity is delivered; ordinary contact callers omit it.
        if before_motion is not None and not bool(before_motion()):
            return {"distance_mm": 0.0, "speed_mps": 0.0}
        duration_ms = max(1, int(round(distance / (speed * 1000.0) * 1000.0)))
        motion_error = None
        try:
            response = await self.control.drive_native(
                vx_mps=speed, vy_mps=0.0, w_rad_s=w,
                duration_ms=duration_ms, timeout=10.0,
            )
            if allow_charging and (
                not isinstance(response, Mapping) or response.get("ret_code", 0) not in (0, None)
            ):
                raise RuntimeError(f"CONTACT_PUSH_MOTION_REJECTED: API2010 seating response {response!r}")
            await asyncio.sleep(duration_ms / 1000.0 + 0.03)
        except TimeoutError as exc:
            motion_error = TimeoutError(
                f"CONTACT_PUSH_MOTION_TIMEOUT: API2010 forward ACK: {exc or type(exc).__name__}")
            raise motion_error from exc
        except BaseException as exc:
            motion_error = exc
            raise
        finally:
            try:
                await self.control.drive_native(
                    vx_mps=0.0, vy_mps=0.0, w_rad_s=0.0, duration_ms=100, timeout=10.0
                )
            except TimeoutError as exc:
                if isinstance(motion_error, asyncio.CancelledError):
                    raise motion_error
                detail = f"CONTACT_PUSH_ZERO_TIMEOUT: API2010 zero ACK: {exc or type(exc).__name__}"
                if motion_error is not None:
                    detail = f"{motion_error}; {detail}"
                    if not isinstance(motion_error, TimeoutError):
                        raise RuntimeError(detail) from motion_error
                raise TimeoutError(detail) from exc
        return {
            "distance_mm": distance, "speed_mps": speed,
            "imu_heading_error_deg": math.degrees(err),
            "imu_correction_deg_s": math.degrees(w),
            "imu_reference_yaw_rad": heading,
        }

    async def turn(self, angle: float, angular_speed: float, mode: Any = None) -> None:
        await self.navigation.turn(angle, angular_speed, mode)

    async def enable_motor(self) -> None:
        await self.io.set_all_motors(True)

    async def disable_motor(self) -> None:
        await self.io.set_all_motors(False)

    async def set_motor(self, motor_name: str, enable: bool) -> Any:
        return await self.io.set_motor(motor_name, enable)

    async def dock(self, **params: Any) -> None:
        del params
        raise NotImplementedError(
            "SEER docking is not exposed because the supplied API defines no "
            "vendor-confirmed docking command"
        )

    async def localize(
        self,
        target: str,
        goal: Optional[str],
        poseX: Optional[float],
        poseY: Optional[float],
        poseTh: Optional[float],
    ) -> None:
        del goal
        if str(target).lower() == "auto":
            await self.control.relocate(auto=True, x=0.0, y=0.0, angle=0.0)
            return
        if poseX is None or poseY is None or poseTh is None:
            raise ValueError("Manual SEER localization requires poseX, poseY and poseTh")
        await self.control.relocate(
            auto=False, x=poseX, y=poseY, angle=poseTh
        )

    async def drive(
        self, trans: float, rot: float, speed: float, lat: float
    ) -> None:
        del speed
        await self.control.drive(vx=trans, vy=lat, w=rot)

    # ------------------------------------------------------------------
    # SEER-specific operations
    # ------------------------------------------------------------------
    async def relocation(
        self,
        *,
        auto: bool = True,
        x: float = 0.0,
        y: float = 0.0,
        angle: float = 0.0,
    ) -> None:
        await self.control.relocate(auto=auto, x=x, y=y, angle=angle)

    async def map_switch(self, map_name: str) -> None:
        await self.control.switch_map(map_name)
        await self.refresh_map_cache(force_map_name=map_name)

    async def set_map(self, name: str, gap: float = -1) -> None:
        del gap
        await self.map_switch(name)

    async def get_map_name(self, timeout: float = 3.0, gap: float = -1) -> str:
        del gap
        response = await self.send_command("query_map", timeout=timeout)
        if isinstance(response, Mapping):
            self._process_status(ApiNumber.STATUS_MAP, response)
        return self._current_map

    async def free_nav(self, x: float, y: float, theta: float) -> None:
        await self.navigation.free_nav(x, y, theta)

    async def pause_navigation(self) -> None:
        await self.navigation.pause()

    async def resume_navigation(self) -> None:
        await self.navigation.resume()

    async def cancel_navigation(self) -> None:
        await self.navigation.cancel()

    async def set_do(self, do_id: int, status: bool) -> None:
        await self.io.set_do(do_id, status)

    async def read_di(self, di_id: int) -> Optional[bool]:
        return await self.io.read_di(di_id)

    async def jack_load(self) -> Any:
        return await self.navigation.jack_load()

    async def jack_unload(self) -> Any:
        return await self.navigation.jack_unload()

    async def get_task_status(self) -> Mapping[str, Any]:
        return await self.status_service.get_task()

    async def get_blocked(self) -> Mapping[str, Any]:
        return await self.status_service.get_blocked()

    async def get_emergency_state(self) -> Mapping[str, Any]:
        return await self.status_service.get_emergency()

    async def set_soft_emergency(self, status: bool) -> bool:
        enabled = bool(status)
        if enabled:
            # Emergency activation must never wait for task control.  Assert
            # API 6004 first, then permanently cancel the suspended Path Nav
            # so releasing the switch cannot resume the previous movement.
            await self.io.set_soft_emergency(True)
            self._emergency_cancel_confirmed = False
            try:
                await self.navigation.cancel()
            except Exception as exc:
                raise RuntimeError(
                    "SEER emergency is ACTIVE, but navigation cancellation failed; "
                    "emergency release is blocked until cancellation succeeds"
                ) from exc
            self._emergency_cancel_confirmed = True
        else:
            # After a client/WebUI restart the controller may already be in
            # software emergency while the in-memory latch is unknown.  Retry
            # TASK_CANCEL before release and fail closed if it is not accepted.
            if self._soft_emergency and not self._emergency_cancel_confirmed:
                try:
                    await self.navigation.cancel()
                except Exception as exc:
                    raise RuntimeError(
                        "SEER emergency remains ACTIVE because navigation "
                        "cancellation could not be confirmed"
                    ) from exc
                self._emergency_cancel_confirmed = True
            await self.io.set_soft_emergency(False)
            self._emergency_cancel_confirmed = False
        return self._soft_emergency

    async def toggle_soft_emergency(self) -> bool:
        """Re-read live state, then toggle SEER software emergency output."""

        await self.get_emergency_state()
        return await self.set_soft_emergency(not self._soft_emergency)

    async def get_map_info(self) -> Mapping[str, Any]:
        return await self.status_service.get_map()

    async def download_map(self, map_name: Optional[str] = None) -> Mapping[str, Any]:
        """Download a SEER ``.smap`` JSON body through CONFIG API 4011."""

        name = str(map_name or self._current_map or "").strip()
        if not name:
            await self.get_map_info()
            name = str(self._current_map or "").strip()
        if not name:
            raise ValueError("SEER controller did not report a current map name")
        response = await self.send_command(
            "download_map",
            timeout=max(self._map_download_timeout_sec, self.command_timeout),
            map_name=name,
        )
        if not isinstance(response, Mapping):
            raise ValueError("SEER map download returned a non-object JSON body")
        if not isinstance(response.get("header"), Mapping):
            raise ValueError("SEER map download response has no map header")
        self._map_raw = dict(response)
        self._apply_downloaded_map_nodes(response)
        return response

    def _apply_downloaded_map_nodes(self, raw: Mapping[str, Any]) -> None:
        """Expose named SEER advanced points to the unmodified adapter.

        The adapter uses ``_map_nodes`` to resolve nearest/lastNodeId. SEER map
        coordinates are native m/rad, while that cache must use factsheet units.
        """

        result: Dict[str, Any] = {}
        points = raw.get("advancedPointList")
        if not isinstance(points, list):
            self._map_nodes = result
            return
        for item in points:
            if not isinstance(item, Mapping):
                continue
            name = str(item.get("instanceName", "")).strip()
            pos = item.get("pos")
            if not name or not isinstance(pos, Mapping):
                continue
            try:
                x = self.position_from_native(float(pos["x"]))
                y = self.position_from_native(float(pos["y"]))
                theta = self.angle_from_native(float(item.get("dir", 0.0)))
            except (KeyError, TypeError, ValueError):
                continue
            result[name] = (x, y, theta)
        self._map_nodes = result

    async def refresh_map_cache(
        self, *, force_map_name: Optional[str] = None
    ) -> Optional[Mapping[str, Any]]:
        """Download and atomically publish this AMR's live map cache.

        STATE API 1300 only reports map metadata.  The WebUI needs CONFIG API
        4011, which transfers the complete .smap JSON.  Retry only this
        read-only operation so a transient wireless/config-port delay does not
        leave a member without ``seer-map.json``.
        """

        if ApiPort.CONFIG not in self._ports:
            return None
        requested = str(force_map_name or "").strip()
        last_exc: Optional[BaseException] = None
        for attempt in range(1, self._map_download_retries + 1):
            try:
                name = requested
                if not name:
                    await self.get_map_info()
                    name = str(self._current_map or "").strip()
                if not name:
                    raise ValueError("SEER controller did not report a current map name")
                started = time.monotonic()
                raw = await self.download_map(name)
                if self._map_cache_path is not None:
                    await asyncio.to_thread(write_map_cache, self._map_cache_path, raw)
                elapsed = time.monotonic() - started
                point_count = len(raw.get("advancedPointList") or []) if isinstance(raw, Mapping) else 0
                print(
                    "[SEER MAP REFRESHED] "
                    f"ip={self.robot_ip} map={name} points={point_count} "
                    f"elapsed={elapsed:.2f}s cache={self._map_cache_path or '-'}"
                )
                return raw
            except asyncio.CancelledError:
                raise
            except Exception as exc:  # read-only API; safe to retry
                last_exc = exc
                print(
                    "[SEER MAP DOWNLOAD RETRY] "
                    f"ip={self.robot_ip} attempt={attempt}/{self._map_download_retries} "
                    f"error={type(exc).__name__}: {exc!r}"
                )
                if attempt < self._map_download_retries:
                    await asyncio.sleep(min(2.0, 0.5 * attempt))
        assert last_exc is not None
        raise last_exc

    def get_path_point_pose(self, name: str) -> Any:
        """Return a cached PathPoint pose when present (ZIP 5 compatibility)."""

        return self._map_path_points.get(str(name))

    # ------------------------------------------------------------------
    # JiBot Um* aliases used by legacy startup/test code
    # ------------------------------------------------------------------
    async def um_connect(self, gap: float = -1) -> None:
        del gap
        await self.connect()

    async def um_drive(
        self, trans: float, rot: float, speed: float, lat: float, gap: float = -1
    ) -> None:
        del gap, speed
        # SEER WebUI values are m/s and deg/s. API 2010 receives rad/s.
        limits = self.manual_drive_limits
        limits.validate_command(
            vx_mps=float(trans), vy_mps=float(lat), angular_deg_s=float(rot)
        )
        await self.control.drive_native(
            vx_mps=float(trans),
            vy_mps=float(lat),
            w_rad_s=math.radians(float(rot)),
            duration_ms=limits.motion_duration_ms,
        )

    async def um_get_battery_info(self, gap: float = -1) -> Mapping[str, Any]:
        return await self.get_battery_info(gap)

    async def um_get_loc_state(self, gap: float = -1) -> Mapping[str, Any]:
        return await self.get_localization_info(gap)

    async def um_get_motor_state(self, gap: float = -1) -> Optional[bool]:
        return await self.get_motor_state(gap)

    async def um_get_robot_info(self, gap: float = -1) -> Mapping[str, Any]:
        return await self.get_robot_info(gap)

    async def um_goto(
        self,
        target: str,
        goal: Optional[str] = None,
        poseX: Optional[float] = None,
        poseY: Optional[float] = None,
        poseTh: Optional[float] = None,
        strict: Optional[bool] = None,
        gap: float = -1,
    ) -> None:
        del gap
        if str(target).lower() in {"goal", "point", "station"}:
            if goal is None:
                raise ValueError("SEER station navigation requires goal")
            await self.goto_point(goal, bool(strict))
            return
        if poseX is None or poseY is None or poseTh is None:
            raise ValueError("SEER pose navigation requires poseX, poseY and poseTh")
        await self.goto_xyz(poseX, poseY, poseTh, bool(strict))

    async def um_localize(
        self,
        target: str,
        goal: Optional[str],
        poseX: Optional[float],
        poseY: Optional[float],
        poseTh: Optional[float],
        gap: float = -1,
    ) -> None:
        del gap
        await self.localize(target, goal, poseX, poseY, poseTh)

    async def um_set_motor(self, flag: bool, gap: float = -1) -> None:
        del gap
        if flag:
            await self.enable_motor()
        else:
            await self.disable_motor()

    async def um_stop(self, gap: float = -1) -> None:
        del gap
        await self.stop_motion()

    async def um_dock(self, gap: float = -1, **params: Any) -> None:
        del gap
        await self.dock(**params)

    # ------------------------------------------------------------------
    # Status polling and cache views
    # ------------------------------------------------------------------
    _POLL_QUERIES = SeerStatusService.POLL_QUERIES

    async def _poll_loop(self) -> None:
        while self._running:
            try:
                await self._poll_once()
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                print(f"[SEER POLL ERROR] {exc}")
            await asyncio.sleep(self.status_poll_interval_sec)

    async def _poll_once(self) -> None:
        await self.status_service.poll_once()
        self.motor_recovery.observe()

    async def _map_cache_loop(self) -> None:
        while self._running:
            try:
                await self.refresh_map_cache()
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                print(f"[SEER MAP ERROR] {exc}")
            await asyncio.sleep(self._map_refresh_interval_sec)

    def _process_status(self, api_number: int, payload: Mapping[str, Any]) -> None:
        self.status_service.apply(api_number, payload)

    def _apply_loc(self, payload: Mapping[str, Any]) -> None:
        self.status_service._apply_location(payload)

    def _apply_battery(self, payload: Mapping[str, Any]) -> None:
        self.status_service._apply_battery(payload)

    @property
    def x(self) -> float:
        return self._x

    @property
    def y(self) -> float:
        return self._y

    @property
    def th(self) -> float:
        return self._th

    @property
    def battery(self) -> Optional[float]:
        return self._battery

    @property
    def status(self) -> str:
        return self._status

    @property
    def mode(self) -> str:
        return self._mode

    @property
    def station(self) -> str:
        return self._station

    @property
    def charging(self) -> bool:
        return self._charging

    @property
    def motor_flag(self) -> bool:
        return self._motor_flag

    @property
    def localization_score(self) -> float:
        return self._localization_score

    # ------------------------------------------------------------------
    # Out-of-band telemetry injection (same surface as JiBot)
    # ------------------------------------------------------------------
    def set_bms(self, voltage: float, current: float) -> None:
        self._battery_voltage = float(voltage)
        self._battery_current = float(current)
        self._bms_last_update = time.monotonic()

    def clear_bms(self) -> None:
        self._battery_voltage = None
        self._battery_current = None

    def set_robot_safety(self, safety: Mapping[str, Any]) -> None:
        self._robot_safety = dict(safety)
        self._robot_safety_last_update = time.monotonic()
        for key in ("motor_enable_status", "motor_enabled", "motor_flag"):
            if key in safety:
                self._motor_flag = bool(safety[key])
                self._motor_flag_source = f"robot_safety:{key}"
                break

    def clear_robot_safety(self) -> None:
        self._robot_safety = {}


if TYPE_CHECKING:
    from amr_client_contract import AmrClient  # pyright: ignore[reportMissingImports]

    def _assert_conforms(client: SeerClient) -> "AmrClient":
        return client
