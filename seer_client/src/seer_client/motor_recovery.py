"""One motor-recovery path: delay 5s, software stop 5s, readback 15s, at most 3 attempts.

No disable/enable or clear-fault recovery loop exists. Physical/operator stops
are never released, and no motion or task resume is issued by recovery.
"""
from __future__ import annotations

import asyncio
from contextvars import ContextVar
from functools import wraps
import json
import math
import os
import re
import time
from collections.abc import Mapping
from datetime import datetime, timezone
from pathlib import Path

from .protocol import ApiNumber
from .commands import COMMAND_CATALOG
from .runtime_mailbox import atomic_write_json, read_json_snapshot

RECENT_ATTEMPT_LIMIT = 32
FAST_ALARM_INTERVAL_S = .25
_MOTOR_ACTION = ContextVar('seer_motor_action', default=None)
SETTINGS_FILENAME = 'seer-motor-recovery-settings.json'
DEFAULT_MOTORS = ('Motor', 'Motor1')


def strategy_default():
    return 'soft_estop_pulse'


def load_settings(runtime, *, robot_ip):
    path = Path(runtime) / SETTINGS_FILENAME
    if not path.exists():
        return dict(enabled=False,strategy=strategy_default())
    data = read_json_snapshot(path)
    if (not isinstance(data, dict) or data.get('schema') != 1
            or data.get('robot_ip') != str(robot_ip) or type(data.get('enabled')) is not bool):
        raise ValueError('모터 자동 복구 설정 형식/AMR IP 확인 필요')
    return dict(data,strategy='soft_estop_pulse')


def save_settings(runtime, *, robot_ip, enabled):
    if type(enabled) is not bool:
        raise ValueError('모터 자동 복구 체크값은 true/false여야 합니다')
    data = dict(schema=1, robot_ip=str(robot_ip), enabled=enabled, strategy=strategy_default(), updated_at=time.time())
    atomic_write_json(Path(runtime) / SETTINGS_FILENAME, data)
    return data


def motor_motion_action(run):
    """Identify an old camera/contact action's normal stop during its drain."""
    @wraps(run)
    async def wrapped(vehicle, *args, **kwargs):
        token = _MOTOR_ACTION.set(vehicle)
        try:
            return await run(vehicle, *args, **kwargs)
        finally:
            _MOTOR_ACTION.reset(token)
    return wrapped


def diagnostic_value(value, depth=0):
    """Keep feedback JSON finite, bounded, and readable in the operator UI."""
    if depth > 6:
        return str(value)[:200]
    if isinstance(value, float) and not math.isfinite(value):
        return str(value)
    if isinstance(value, Mapping):
        return {str(key): diagnostic_value(item, depth + 1) for key, item in list(value.items())[:24]}
    if isinstance(value, (list, tuple)):
        return [diagnostic_value(item, depth + 1) for item in value[:24]]
    if isinstance(value, str):
        return value[:1800]
    return value


class MotorRecoveryError(RuntimeError):
    pass






def alarm_code(item):
    if isinstance(item, Mapping):
        for key in ('code', 'error_code', 'id'):
            if key in item:
                return alarm_code(item[key])
        keys = [key for key in item if str(key).isdigit()]
        return int(keys[0]) if len(keys) == 1 else None
    if isinstance(item, bool):
        return None
    if isinstance(item, int) or (isinstance(item, str) and item.isdigit()):
        return int(item)
    return None


def has_motor_fault(payload):
    errors = payload.get('errors', []) if isinstance(payload, Mapping) else []
    return isinstance(errors, list) and any(alarm_code(item) == 52135 for item in errors)


def fault_motors(payload, allowed_names):
    """Require complete alarms, only 52135, exact 0x2000, known motor names."""
    if not isinstance(payload, Mapping) or not all(isinstance(payload.get(key), list)
                                                  for key in ('errors', 'fatals')):
        raise MotorRecoveryError('최신 errors/fatals 전체 목록 확인 필요')
    if payload['fatals']:
        raise MotorRecoveryError('다른 치명 오류가 있어 자동 모터 복구 보류')
    errors = payload['errors']
    if not errors:
        return ()
    if any(alarm_code(item) != 52135 for item in errors):
        raise MotorRecoveryError('52135 이외 오류 동시 발생 · 자동 복구 보류')
    allowed = set(allowed_names)
    names = set()
    for item in errors:
        text = json.dumps(item, ensure_ascii=False)
        matches = re.findall(r'(?<![A-Za-z0-9_./-])([A-Za-z][A-Za-z0-9_.-]*?)\s*[-:=]\s*-?0x([0-9a-fA-F]+)\b', text)
        codes = re.findall(r'0x([0-9a-fA-F]+)\b', text)
        if (not matches or len(matches) != len(codes)
                or any(int(bits, 16) != 0x2000 for bits in codes)):
            raise MotorRecoveryError('52135 모터 이름/정확한 0x2000 코드 확인 필요')
        for name, _ in matches:
            if name not in allowed:
                raise MotorRecoveryError(f'설정/모델에 없는 모터 {name} · 자동 복구 보류')
            names.add(name)
    return tuple(sorted(names))


def disabled_motors(payload, allowed_names):
    """Only a manual request may restore motors reported disabled (54025)."""
    names = set()
    for item in payload.get('warnings', []):
        if alarm_code(item) != 54025:
            continue
        text = ' '.join(str(v) for k,v in item.items() if k in ('desc','message','msg'))
        match = re.search(r'Motor\s+Disable\s*:\s*([^"\n]+)', text, re.I)
        found = [s.strip() for s in match[1].split(',') if s.strip()] if match else []
        if not found or any(name not in allowed_names for name in found):
            raise MotorRecoveryError('54025 비활성 모터 이름 확인 필요')
        names.update(found)
    return tuple(sorted(names))


def enabled_feedback(payload):
    for key in ('motor_flag','motor_enabled','motor_enable_status'):
        value = payload.get(key)
        if type(value) is bool:
            return value
        if type(value) is int and value in (0,1):
            return bool(value)
        if isinstance(value,str) and value.lower() in ('true','false','1','0'):
            return value.lower() in ('true','1')
    return None


def walk_motor_names(payload):
    """Read exact enabled drive-motor names from the controller's robot.model."""
    if isinstance(payload, str):
        try:
            payload = json.loads(payload)
        except ValueError:
            return ()
    if not isinstance(payload, Mapping):
        return ()
    groups = payload.get('deviceTypes')
    if not isinstance(groups, list):
        for key in ('model', 'robot_model', 'data'):
            if key in payload:
                found = walk_motor_names(payload[key])
                if found:
                    return found
        return ()
    names = []
    for group in groups:
        if not isinstance(group, Mapping) or group.get('name') != 'motor':
            continue
        for device in group.get('devices', []):
            if not isinstance(device, Mapping) or device.get('isEnabled') is not True:
                continue
            params = {p.get('key'): p for p in device.get('deviceParams', []) if isinstance(p, Mapping)}
            function = params.get('func', {}).get('comboParam', {}).get('childKey')
            name = device.get('name')
            if function == 'walk' and isinstance(name, str) and name:
                names.append(name)
    return tuple(sorted(set(names)))


class SeerMotorRecovery:
    def __init__(self, client, *, enabled=None):
        self.client = client
        self.enabled = (os.getenv('SEER_MOTOR_52135_RECOVERY', '0').lower() not in ('0', 'false', 'off')
                        if enabled is None else bool(enabled))
        self.strategy = strategy_default()
        self.task = None
        self.attempted = False
        self.clear_since = None
        self.last_attempt = -math.inf
        self._closing = False
        self.abort_requested = False
        self.last_rpc = {}
        cache_path = str(os.getenv('SEER_STATUS_CACHE_PATH', '') or '').strip()
        self.log_path = Path(cache_path).with_name('seer-motor-recovery.jsonl') if cache_path else None
        self.settings_path = Path(cache_path).with_name(SETTINGS_FILENAME) if cache_path else None
        self._settings_checked_at = -math.inf
        self.source = ''
        self._owned_names = ()
        self._monitor_task = None
        self.fault_serial = 0
        self.operator_stop_serial = 0
        self._exact_fault_active = False
        from .motor_recovery_outputs import MotorRecoveryOutputs
        self.outputs = MotorRecoveryOutputs(self)
        self._publish('IDLE', '52135 / 0x2000 정지 후 모터 복구 감시' if self.enabled else '자동 모터 복구 비활성')
        self.refresh_settings(force=True)

    def refresh_settings(self, *, force=False):
        now = time.monotonic()
        if not force and now-self._settings_checked_at < .5:
            return
        self._settings_checked_at = now
        if self.settings_path is None or not self.settings_path.exists():
            return
        try:
            data = load_settings(self.settings_path.parent, robot_ip=self.client.robot_ip)
            enabled = data['enabled']
            self.strategy=data['strategy']
            self.client._motor_recovery_status.pop('settings_error', None)
        except (OSError, ValueError, TypeError) as exc:
            enabled = False
            self.client._motor_recovery_status['settings_error'] = str(exc)
        changed = self.enabled != enabled
        self.enabled = enabled
        self.client._motor_recovery_status['enabled'] = enabled
        if changed and not self.active and self.client._motor_recovery_status.get('state') == 'IDLE':
            self._publish('IDLE', '52135 / 0x2000 정지 후 모터 복구 감시' if enabled else '자동 모터 복구 비활성')
        if not enabled and self.active and self.source == 'automatic':
            self.abort_requested = True

    @property
    def active(self):
        return self.task is not None and not self.task.done()

    def owns_current_task(self):
        return self.task is asyncio.current_task()

    def driver_reset_allowed(self,name):
        return False # Recovery never grants an exception for motor enable/reset APIs.

    def start(self):
        self._closing = False
        if self._monitor_task is None or self._monitor_task.done():
            self._monitor_task = asyncio.create_task(self._monitor(), name='seer-motor-fast-alarm')

    async def _monitor(self):
        while not self._closing:
            try:
                self.refresh_settings()
                age = time.monotonic()-float(getattr(self.client, '_motor_alarm_sample_at', 0.) or 0.)
                if self.enabled and not self.active and age >= FAST_ALARM_INTERVAL_S:
                    await self._alarms()
                    self.observe()
                from .motor_charge_watch import tick
                await tick(self)
                self.client._motor_recovery_status.pop('monitor_error', None)
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                self.client._motor_recovery_status['monitor_error'] = f'{type(exc).__name__}: {exc}'
            await asyncio.sleep(FAST_ALARM_INTERVAL_S)

    def external_stop(self):
        if not self.owns_current_task() and _MOTOR_ACTION.get() is not self.client:
            self.operator_stop_serial += 1
        if not self.active or self.owns_current_task():
            return
        # Only the old camera/contact action may finish its own stop cleanup.
        # A separate operator stop vetoes automatic ON even while STOPPING.
        if (getattr(self.client, '_motor_recovery_status', {}).get('state') in {'STOPPING','RECOVERY_DELAY','PULSE_PRECHECK'}
                and _MOTOR_ACTION.get() is self.client):
            return
        self.abort_requested = True

    def note_fault(self):
        try:
            exact = bool(fault_motors(getattr(self.client, '_controller_alarms', {}), self._names()))
        except MotorRecoveryError:
            exact = False
        if exact and not self._exact_fault_active:
            self.fault_serial += 1
        self._exact_fault_active = exact

    def _publish(self, state, message, **extra):
        previous = getattr(self.client, '_motor_recovery_status', {})
        snapshot = {**previous, 'version': 'MOTOR_52135_V21', 'feature_version': 'MOTOR_CHARGER_START_V40',
                    'enabled': self.enabled, 'source': self.source, 'strategy':self.strategy,
                    'state': state, 'message': message, 'updated_at': time.time(),
                    'log_path': str(self.log_path or ''), **extra}
        self.client._motor_recovery_status = snapshot
        if previous.get('state') != state or previous.get('message') != message:
            print(f'[SEER MOTOR RECOVERY] {state}: {message}')
            self._log({'event': 'state', **snapshot})
            recorder = getattr(self.client, 'recorder', None)
            if recorder is not None:
                try:
                    recorder.record_event('motor_recovery', **snapshot)
                except Exception:
                    pass

    def _log(self, event):
        if self.log_path is None:
            return
        try:
            self.log_path.parent.mkdir(parents=True, exist_ok=True)
            if self.log_path.exists() and self.log_path.stat().st_size > 5_000_000:
                self.log_path.replace(self.log_path.with_suffix('.jsonl.1'))
            with self.log_path.open('a', encoding='utf-8') as stream:
                stream.write(json.dumps(diagnostic_value(event), ensure_ascii=False, allow_nan=False) + '\n')
        except OSError as exc:
            self.client._motor_recovery_status['log_error'] = str(exc)

    def _record_rpc(self, record):
        record = diagnostic_value(record)
        self.last_rpc = record
        status = self.client._motor_recovery_status
        status['last_operation'] = record
        status['recent_operations'] = (status.get('recent_operations', []) + [record])[-64:]
        self._log({'event': 'rpc', **record})

    def _names(self):
        return (getattr(self.client, '_walk_motor_names', ())
                or getattr(getattr(self.client, 'io', None), 'motor_names', ()) or DEFAULT_MOTORS)

    def observe(self):
        self.refresh_settings()
        if self._closing or self.active or getattr(self,'_manual_request_pending',False):
            return
        payload = getattr(self.client, '_controller_alarms', {})
        age = time.monotonic() - float(getattr(self.client, '_motor_alarm_sample_at', 0.) or 0.)
        if not 0. <= age <= 5.:
            return
        if not has_motor_fault(payload):
            if isinstance(payload, Mapping) and payload.get('errors') == [] and payload.get('fatals') == []:
                if (getattr(self.client,'_motor_recovery_hold',False)
                        and time.monotonic()-getattr(self,'_reconcile_last',-math.inf)>=1.):
                    self._reconcile_last=time.monotonic()
                    from .motor_pulse_release import reconcile
                    self.task=asyncio.create_task(reconcile(self),name='seer-motor-clear-state-readback')
                self.clear_since = self.clear_since or time.monotonic()
                if time.monotonic() - self.clear_since >= 10.:
                    self.attempted = False
            return
        if not self.enabled:
            return
        self.clear_since = None
        if self.attempted or time.monotonic() - self.last_attempt < 120.:
            return
        try:
            names = fault_motors(payload, self._names())
        except MotorRecoveryError as exc:
            self._publish('WAITING', str(exc))
            return
        if not names:
            return
        self._begin(names, source='automatic')

    def _begin(self, names, *, source):
        # Invalidate the currently running camera/control session immediately.
        self.source = source
        initial_names=tuple(sorted(set(names)))
        # Motor and Motor1 are the declared drive pair. Their 0x2000 alarms
        # can arrive in different status frames during the initial 2s delay.
        # Fix the group before starting; do not discover a new scope mid-pulse.
        # Only names actually configured/reported by the model join this pair.
        if initial_names and set(initial_names)<=set(DEFAULT_MOTORS):
            configured=set(self._names())
            names=tuple(name for name in DEFAULT_MOTORS if name in configured)
        self._owned_names = tuple(names)
        self.client._motor_recovery_status.update(initial_fault_motors=list(initial_names),
            recovery_scope_motors=list(self._owned_names),scope_check=None)
        self.client._motor_recovery_hold = True
        self.client._motor_recovery_epoch = int(getattr(self.client, '_motor_recovery_epoch', 0)) + 1
        self.attempted = True
        self.last_attempt = time.monotonic()
        self.abort_requested = False
        self._started_at = time.monotonic()
        self._started_operator_serial = self.operator_stop_serial
        self.outputs.begin()
        from .dock_motor_charger_hold import retain_on_motor_fault
        retain_on_motor_fault(self.client)  # Capture this incident before a fast recovery clears its alarm.
        self.client._motor_recovery_status.pop('failure', None)
        self.client._motor_recovery_status.pop('cleanup_error', None)
        self.client._motor_recovery_status.pop('cancellation', None)
        if getattr(self.client, '_dock_charge_in_progress', False):
            self.client._mode3_output_stop_requested = True
        manager = getattr(self.client, 'auto_charge', None)
        if manager is not None:
            manager._dock_charge_fault_latched = True
            manager._dock_charge_last_error = '52135 모터 복구 · 기존 도킹 재시작 금지 · 현장 확인 후 새 요청 필요'
        from .motor_soft_pulse import run
        operation=run(self,names)
        self.task = asyncio.create_task(operation, name='seer-motor-52135-recovery')

    async def recover_now(self):
        if self._closing or self.active or getattr(self,'_manual_request_pending',False):
            raise MotorRecoveryError('모터 복구가 이미 실행 중이거나 Adapter 종료 중입니다')
        self._manual_request_pending=True
        try:
            return await self._manual_recover()
        finally:
            self._manual_request_pending=False

    async def _manual_recover(self):
        """One operator request, independent of the automatic checkbox."""
        if self._closing or self.active:
            raise MotorRecoveryError('모터 복구가 이미 실행 중이거나 Adapter 종료 중입니다')
        payload = await self._alarms()
        if self.active:
            raise MotorRecoveryError('자동 모터 복구가 이미 시작되었습니다')
        names = tuple(sorted(set(fault_motors(payload, self._names())) | set(disabled_motors(payload, self._names()))))
        if not names:
            operator=self.operator_stop_serial
            from .motor_pulse_release import inputs
            flags=await inputs(self)
            if self.active or operator!=self.operator_stop_serial:
                raise MotorRecoveryError('상태 확인 중 새 복구/사용자 정지 · 중복 실행 안 함')
            if flags['soft_emc'] is True:
                names=self._owned_names or self._names()
        if not names and getattr(self.client,'_motor_recovery_hold',False):
            from .motor_pulse_release import reconcile
            await reconcile(self)
            if not getattr(self.client,'_motor_recovery_hold',False):
                return dict(self.client._motor_recovery_status)
            self.source='manual'
            self._publish('WAITING','현재 0x2000 알람 없음 · 실제 EMC/모터 정지 재확인 필요 · 비상정지 재인가 안 함')
            return dict(self.client._motor_recovery_status)
        if not names:
            self.source = 'manual'
            self._publish('NO_FAULT', '현재 52135 / 0x2000 오류 없음 · 모터 상태 변경 없음')
            return dict(self.client._motor_recovery_status)
        self._begin(names, source='manual')
        await self.task
        return dict(self.client._motor_recovery_status)

    async def close(self):
        self._closing = True
        if self._monitor_task is not None:
            self._monitor_task.cancel()
            try:
                await self._monitor_task
            except asyncio.CancelledError:
                pass
            self._monitor_task = None
        task = self.task
        if task is not None and not task.done():
            task.cancel()
            try:
                await task
            except asyncio.CancelledError:
                pass
        self.task = None

    async def _command(self, command, **body):
        started = time.monotonic()
        record = {'at': datetime.now(timezone.utc).isoformat(), 'operation': command,
                  'api': int(COMMAND_CATALOG[command].api), 'request': dict(body)}
        # Preserve the operation even if an outer deadline cancels a request
        # while it is waiting for the shared CONFIG connection lock.
        self.last_rpc = diagnostic_value(record)
        self.client._motor_recovery_status['pending_operation'] = self.last_rpc
        response = None
        try:
            response = await self.client.send_command(command, timeout=1.5, **body)
            read_only = command.startswith('query_')
            code = response.get('ret_code', 0 if read_only else None) if isinstance(response, Mapping) else None
            if not isinstance(response, Mapping) or type(code) is not int or code != 0:
                detail = diagnostic_value(response)
                raise MotorRecoveryError(f'{command}/API{record["api"]} 응답 수락 미확인: {detail}')
            record.update(response=diagnostic_value(response), accepted=True,
                          elapsed_ms=round((time.monotonic()-started)*1000., 1))
            self._record_rpc(record)
            return response
        except asyncio.CancelledError:
            record.update(response=None, accepted=False, exception_type='CancelledError',
                          exception='상위 복구 제한 시간 초과 또는 취소로 응답 확인 중단')
            self._record_rpc(record)
            raise
        except Exception as exc:
            if isinstance(exc, TimeoutError):
                reason = f'{command}/API{record["api"]} 통신 응답 제한 1.5초 초과 · 요청={body}'
            else:
                reason = str(exc) or type(exc).__name__
            record.update(response=diagnostic_value(getattr(exc, 'payload', response)), accepted=False,
                          exception_type=type(exc).__name__, exception=reason)
            self._record_rpc(record)
            if isinstance(exc, TimeoutError):
                raise MotorRecoveryError(reason) from exc
            raise
        finally:
            self.client._motor_recovery_status.pop('pending_operation', None)

    async def _alarms(self):
        payload = await self._command('query_alarm')
        self.client.status_service.apply(ApiNumber.STATUS_ALARM, payload)
        return payload

    async def _motor_rows(self, names):
        from .motor_feedback import read_motors
        payload = await self._command('query_motor', motor_names=list(names))
        rows = read_motors(payload, names)
        self.client._motor_recovery_status['motor_feedback_1040'] = rows
        return rows

    async def _check_estop(self):
        safety=await self._command('query_emergency')
        self.client.status_service.apply(ApiNumber.STATUS_EMERGENCY,safety)
        flags={key:safety.get(key,'미수신') for key in ('emergency','driver_emc','soft_emc')}
        self.client._motor_recovery_status['safety_inputs']=flags
        if any(safety.get(key) is not False for key in flags):
            raise MotorRecoveryError(f'비상정지/드라이버 EMC 해제 실상태 미확인 {flags} · 출력 복원 보류')
        return safety

    async def _safe_and_stopped(self, *, samples=2):
        for index in range(samples):
            self.refresh_settings(force=True)
            if self.abort_requested or self._closing:
                raise MotorRecoveryError('사용자 정지/모터 OFF 또는 종료 요청 · 자동 활성화 금지')
            await self._check_estop()
            speed = await self._command('query_speed')
            try:
                values = [float(speed[key]) for key in ('vx', 'vy', 'w')]
                valid = all(math.isfinite(v) for v in values)
            except (KeyError, ValueError, TypeError, OverflowError):
                valid = False
            if not valid or any(abs(v) > cap for v, cap in zip(values, (.001, .001, .005))):
                measured = {key: diagnostic_value(speed.get(key, '미수신')) for key in ('vx', 'vy', 'w')}
                raise MotorRecoveryError(f'API1005 실제 정지 미확인 {measured} · 기준 vx/vy≤0.001m/s w≤0.005rad/s · 활성화 금지')
            self.client.status_service.apply(ApiNumber.STATUS_SPEED,speed)
            if index+1 < samples:
                await asyncio.sleep(.03)




