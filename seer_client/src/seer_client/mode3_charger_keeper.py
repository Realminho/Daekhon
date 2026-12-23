"""Bounded MANUAL START readback/repair while mode3 owns contact motion.

START request readback is allowed to precede actual pin contact/current. It is
never used as the AMR charging proof returned by dock_charge.
"""
from __future__ import annotations

import asyncio
import math
from collections.abc import Mapping


class ChargerContactGuardError(RuntimeError):
    pass


def contact_guard(vehicle):
    manager = getattr(vehicle, 'auto_charge', None)
    reasons = []
    if getattr(vehicle, '_emergency', False): reasons.append('EMERGENCY')
    if getattr(vehicle, '_blocked', False): reasons.append('BLOCKED')
    if getattr(vehicle, '_mode3_output_stop_requested', False): reasons.append('OPERATOR_STOP')
    if not getattr(vehicle, '_dock_charge_in_progress', False): reasons.append('DOCK_NOT_ACTIVE')
    from .mode3_output_guard import mode6_return_ready,mode3_output_owned
    mode6_entry=mode3_output_owned(vehicle) and mode6_return_ready(vehicle)
    if not (getattr(vehicle, '_dock_charge_camera_aligned', False) or mode6_entry): reasons.append('PASS_NOT_CONFIRMED')
    if getattr(manager, '_external_departure_override', False): reasons.append('EXTERNAL_DEPARTURE')
    if reasons:
        raise ChargerContactGuardError('MODE3_CHARGER_SAFETY_STOP: ' + ' / '.join(reasons))


def time_left(deadline, remaining=None):
    left = deadline - asyncio.get_running_loop().time()
    if remaining is not None:
        value = float(remaining())
        if not math.isfinite(value):
            raise ValueError('contact remaining time must be finite')
        left = min(left, value)
    if left <= 0.:
        raise RuntimeError('MODE3_CHARGER_START_TIMEOUT: 3초 이내 START 실상태 확인 실패')
    return left


def wire_budget(deadline, remaining=None):
    left = time_left(deadline, remaining)
    return dict(connect_timeout_s=min(.20, left / 4.),
                response_timeout_s=min(.40, left / 2.), total_timeout_s=left)


async def acquire_charger_lock(vehicle, deadline, remaining=None, *, guard_override=None):
    from .webui import _SEER_CHARGER_TX_LOCK
    while True:
        guard_override() if guard_override is not None else contact_guard(vehicle)
        left = time_left(deadline, remaining)
        if _SEER_CHARGER_TX_LOCK.acquire(blocking=False):
            return _SEER_CHARGER_TX_LOCK
        await asyncio.sleep(min(.02, left))


def _readback(physical, initial):
    try:
        current = float(physical.get('output_current'))
    except (TypeError, ValueError):
        current = None
    if current is not None and not math.isfinite(current):
        current = None
    mode = str(physical.get('charging_mode', '') or '').strip().upper()
    equipment = str(physical.get('equipment_status', '') or '').strip().upper()
    output_active = current is not None and current > .3
    mode_active = (bool(mode) and 'CHARGING' in mode and not mode.startswith('NOT_')
                   and equipment not in {'STANDBY', 'IDLE', 'STOPPED'})
    physical_charging = output_active or mode_active
    stopped = (current is not None and abs(current) <= .3
               and (mode in {'NOT_CHARGING', 'IDLE', 'STANDBY'}
                    or (mode in {'SEMI_AUTO_CHARGE', 'SEMI_AUTO_CHARGING'}
                        and equipment in {'STANDBY', 'IDLE', 'STOPPED'})))
    setting_started = initial.get('start_charging') is True and initial.get('stop_charging') is False
    return dict(is_manual=physical.get('is_manual'), charging_mode=mode,
        equipment_status=equipment, output_current=current,
        physical_charging=physical_charging, physical_stopped=stopped,
        start_setting_verified=setting_started)


async def _ensure_contact_charger_started_locked(vehicle, *, deadline, remaining=None,
                                                 diagnostics=None, publish=None,
                                                 send_first=False, guard_override=None):
    """Caller owns TX lock. All START writes finish before the next read/retry."""
    from .charger_app_manual import read_charger_app_status, send_charger_control
    from .mode3_charger import _charger_ip, _wire_call
    from .webui import ChargerSequenceBlocked, _charger_status_fields

    diagnostic = diagnostics if diagnostics is not None else {}
    ip = _charger_ip(vehicle)
    baseline = int(getattr(vehicle, '_mode3_charger_contact_baseline_seq',
                           getattr(vehicle, '_charging_status_seq', 0)) or 0)
    vehicle._mode3_charger_contact_baseline_seq = baseline
    acknowledged = bool(diagnostic.get('charger_start_acknowledged', False))
    manual_confirmed = bool(send_first)  # Initial caller just verified MANUAL.
    need_send = bool(send_first)
    last_error = ''

    def emit(stage, message):
        if publish is not None:
            publish('running', stage, message)

    def guard():
        from .high_soc_watch import guard_start
        guard_start(vehicle)
        guard_override() if guard_override is not None else contact_guard(vehicle)
        time_left(deadline, remaining)

    while True:
        guard()
        if need_send and manual_confirmed:
            from .dock_motor_charger_hold import note_start
            note_start(vehicle)
            diagnostic['charger_start_attempts'] = int(diagnostic.get('charger_start_attempts', 0)) + 1
            emit('CHARGER_START_RETRY', 'DO2 유지 · 충전기 MANUAL START 요청 · 3초 내 상태 확인')
            try:
                reply = await _wire_call(send_charger_control, ip, 'start_charge',
                    protocol='rbk16', message_type=1001, manual_mode_for_stop=True,
                    **wire_budget(deadline, remaining))
                acknowledged = acknowledged or bool(isinstance(reply, Mapping) and reply.get('acknowledged'))
                if not isinstance(reply, Mapping) or not reply.get('acknowledged'):
                    last_error = 'START ACK 미확인 · 재전송 전 getStatus 재조회'
            except (OSError, TimeoutError, ValueError) as exc:
                last_error = f'{type(exc).__name__}: {exc}'
            guard()  # A cancelled/unsafe session never sends another START.
            need_send = False

        try:
            payload = await _wire_call(read_charger_app_status, ip,
                **wire_budget(deadline, remaining))
            guard()
            physical, initial = _charger_status_fields(payload)
            if physical.get('is_manual') is False:
                raise ChargerContactGuardError('MODE3_CHARGER_MANUAL_LOST: 접촉 전진 중 수동 모드 해제 · START만으로 복구 불가')
            if physical.get('is_manual') is not True:
                raise ValueError('19106 is_manual 실상태 미확인')
            manual_confirmed = True
            observed = _readback(physical, initial)
            seen = (bool(getattr(vehicle, '_mode3_charger_contact_seen', False))
                    or bool(getattr(vehicle, '_charging', False))
                    or int(getattr(vehicle, '_charging_last_true_seq', 0) or 0) > baseline)
            vehicle._mode3_charger_contact_seen = seen
            verified = (observed['physical_charging']
                        or (observed['start_setting_verified']
                            and not (seen and observed['physical_stopped'])))
            diagnostic['charger_start_readback'] = observed
            diagnostic['charger_physical_charging_reported'] = observed['physical_charging']
            diagnostic['charger_start_acknowledged'] = acknowledged
            diagnostic['charger_start_verified'] = bool(verified)
            if verified:
                source = 'PHYSICAL_CHARGING' if observed['physical_charging'] else 'START_SETTING_READBACK'
                result = dict(start_verified=True, start_acknowledged=acknowledged,
                    verification_source=source, start_pending=not observed['physical_charging'],
                    physical_charging=observed['physical_charging'], readback_19106=observed)
                diagnostic['charger_start_verification_source'] = source
                diagnostic['charger_start_status'] = '충전 상태 보고' if observed['physical_charging'] else '시작대기'
                diagnostic['charger_start_last_error'] = ''
                return result
            last_error = ('AMR charging 이력 후 충전기 출력 정지 · START 재확인'
                          if seen and observed['physical_stopped'] else 'START 설정/충전 상태 미확인')
        except (OSError, TimeoutError, ValueError, ChargerSequenceBlocked) as exc:
            last_error = f'{type(exc).__name__}: {exc}'
        guard()
        diagnostic['charger_start_last_error'] = last_error
        # A missing ACK/read is not proof of START failure. The live status
        # attempt above always precedes another serialized START request.
        need_send = manual_confirmed
        await asyncio.sleep(min(.10, time_left(deadline, remaining)))


async def ensure_contact_charger_started(vehicle, *, timeout_s=3., remaining=None,
                                         diagnostics=None, publish=None):
    """Read/repair MANUAL START only; do not stop or change modes in motion."""
    timeout = float(timeout_s)
    if not math.isfinite(timeout) or not 0. < timeout <= 3.:
        raise ValueError('charger START verification timeout must be 0..3 seconds')
    deadline = asyncio.get_running_loop().time() + timeout
    lock = await acquire_charger_lock(vehicle, deadline, remaining)
    try:
        return await _ensure_contact_charger_started_locked(vehicle, deadline=deadline,
            remaining=remaining, diagnostics=diagnostics, publish=publish)
    finally:
        lock.release()
